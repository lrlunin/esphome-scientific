#include "tango_database.h"

#ifdef USE_TANGO_DATABASE

#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "cdr.h"
#include "giop.h"
#include "tango_device.h"

namespace esphome::tango {

// CORBA object key of the database device (the omniORB INS name DataBaseds binds it to).
static constexpr const char *DATABASE_KEY = "database";
// GIOP 1.2 RequestHeader::response_flags: SYNC_WITH_TARGET, a reply is expected.
static constexpr uint8_t RESPONSE_FLAGS_SYNC_WITH_TARGET = 0x03;
// IOP::ServiceId of the code sets context, and the code sets it announces.
static constexpr uint32_t IOP_CODE_SETS = 1;
static constexpr uint32_t CODESET_ISO_8859_1 = 0x00010001;
static constexpr uint32_t CODESET_UTF16 = 0x00010109;
// Largest reply accepted from the database (fragments included).
static constexpr size_t MAX_REPLY_SIZE = 65536;
// Version stored with exported devices (the IDL version of the served devices).
static constexpr const char *EXPORT_VERSION = "6";

static bool iequals(const std::string &a, const std::string &b) {
  if (a.size() != b.size())
    return false;
  for (size_t i = 0; i < a.size(); i++) {
    if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i])))
      return false;
  }
  return true;
}

static std::string errno_text(const char *what) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%s failed (errno %d)", what, errno);
  return buf;
}

// ======================================================================== //
//                     GIOP client (one blocking connection)                //
// ======================================================================== //

class GiopClient {
 public:
  explicit GiopClient(uint32_t timeout_ms) : timeout_ms_(timeout_ms) {}
  ~GiopClient() { this->close(); }
  GiopClient(const GiopClient &) = delete;
  GiopClient &operator=(const GiopClient &) = delete;

  bool connect(const std::string &host, uint16_t port, std::string &err);
  void close();

  /// Run the Tango command `cmd` on the database device. `argin` writes the Any of
  /// the argument; `out` receives the strings of the returned Any.
  template<typename ArgWriter>
  bool db_command(const char *cmd, ArgWriter argin, std::vector<std::string> &out, std::string &err);

 private:
  bool send_all_(const uint8_t *data, size_t len);
  bool recv_all_(uint8_t *data, size_t len);
  /// Receive one whole reply (fragments reassembled) into `msg`.
  bool recv_reply_(std::vector<uint8_t> &msg, std::string &err);

  int fd_{-1};
  uint32_t timeout_ms_;
  uint32_t next_request_id_{1};
};

bool GiopClient::connect(const std::string &host, uint16_t port, std::string &err) {
  struct addrinfo hints;
  std::memset(&hints, 0, sizeof(hints));
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_STREAM;
  char port_str[8];
  std::snprintf(port_str, sizeof(port_str), "%u", port);
  struct addrinfo *res = nullptr;
  int rc = getaddrinfo(host.c_str(), port_str, &hints, &res);
  if (rc != 0 || res == nullptr) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "cannot resolve '%s' (error %d)", host.c_str(), rc);
    err = buf;
    return false;
  }

  this->fd_ = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
  if (this->fd_ < 0) {
    freeaddrinfo(res);
    err = errno_text("socket()");
    return false;
  }

  // Non-blocking connect, so that an unreachable host costs one timeout and not
  // the whole SYN retry sequence.
  int flags = ::fcntl(this->fd_, F_GETFL, 0);
  ::fcntl(this->fd_, F_SETFL, flags | O_NONBLOCK);
  rc = ::connect(this->fd_, res->ai_addr, res->ai_addrlen);
  freeaddrinfo(res);
  if (rc != 0 && errno != EINPROGRESS) {
    err = errno_text("connect()");
    this->close();
    return false;
  }
  if (rc != 0) {
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(this->fd_, &wfds);
    struct timeval tv;
    tv.tv_sec = static_cast<long>(this->timeout_ms_ / 1000);
    tv.tv_usec = static_cast<long>((this->timeout_ms_ % 1000) * 1000);
    rc = ::select(this->fd_ + 1, nullptr, &wfds, nullptr, &tv);
    int so_error = 0;
    socklen_t len = sizeof(so_error);
    if (rc <= 0 || ::getsockopt(this->fd_, SOL_SOCKET, SO_ERROR, &so_error, &len) != 0 || so_error != 0) {
      char buf[96];
      std::snprintf(buf, sizeof(buf), "cannot connect to %s:%u (%s)", host.c_str(), port,
                    rc == 0 ? "timeout" : (so_error != 0 ? std::strerror(so_error) : "error"));
      err = buf;
      this->close();
      return false;
    }
  }
  ::fcntl(this->fd_, F_SETFL, flags & ~O_NONBLOCK);

  struct timeval tv;
  tv.tv_sec = static_cast<long>(this->timeout_ms_ / 1000);
  tv.tv_usec = static_cast<long>((this->timeout_ms_ % 1000) * 1000);
  ::setsockopt(this->fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  ::setsockopt(this->fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  return true;
}

void GiopClient::close() {
  if (this->fd_ >= 0) {
    ::close(this->fd_);
    this->fd_ = -1;
  }
}

bool GiopClient::send_all_(const uint8_t *data, size_t len) {
  while (len > 0) {
    ssize_t n = ::send(this->fd_, data, len, 0);
    if (n <= 0)
      return false;
    data += n;
    len -= static_cast<size_t>(n);
  }
  return true;
}

bool GiopClient::recv_all_(uint8_t *data, size_t len) {
  while (len > 0) {
    ssize_t n = ::recv(this->fd_, data, len, 0);
    if (n <= 0)
      return false;
    data += n;
    len -= static_cast<size_t>(n);
  }
  return true;
}

bool GiopClient::recv_reply_(std::vector<uint8_t> &msg, std::string &err) {
  msg.clear();
  bool more = true;
  bool first = true;
  while (more) {
    uint8_t head[GIOP_HEADER_LEN];
    if (!this->recv_all_(head, sizeof(head))) {
      err = "no reply from the database (timeout or connection closed)";
      return false;
    }
    GiopHeader h;
    if (!parse_giop_header(head, h) || h.major != 1) {
      err = "the database did not answer with GIOP";
      return false;
    }
    if (h.type == GIOP_CLOSE_CONNECTION || h.type == GIOP_MESSAGE_ERROR) {
      err = h.type == GIOP_CLOSE_CONNECTION ? "the database closed the connection" : "the database refused the request";
      return false;
    }
    if (msg.size() + GIOP_HEADER_LEN + h.size > MAX_REPLY_SIZE) {
      err = "reply of the database too large";
      return false;
    }
    if (first) {
      if (h.type != GIOP_REPLY) {
        err = "unexpected GIOP message from the database";
        return false;
      }
      msg.assign(head, head + sizeof(head));
      size_t off = msg.size();
      msg.resize(off + h.size);
      if (!this->recv_all_(msg.data() + off, h.size)) {
        err = "reply of the database cut short";
        return false;
      }
      first = false;
    } else {
      // GIOP 1.2 Fragment: FragmentHeader_1_2 { ulong request_id; } then the data.
      if (h.type != GIOP_FRAGMENT || h.size < 4) {
        err = "unexpected GIOP message from the database";
        return false;
      }
      uint8_t request_id[4];
      std::vector<uint8_t> chunk(h.size - 4);
      if (!this->recv_all_(request_id, sizeof(request_id)) || !this->recv_all_(chunk.data(), chunk.size())) {
        err = "reply of the database cut short";
        return false;
      }
      msg.insert(msg.end(), chunk.begin(), chunk.end());
    }
    more = h.fragment_follows();
  }
  return true;
}

template<typename ArgWriter>
bool GiopClient::db_command(const char *cmd, ArgWriter argin, std::vector<std::string> &out, std::string &err) {
  out.clear();
  const uint32_t request_id = this->next_request_id_++;

  // ---- GIOP 1.2 Request: any command_inout(in string command, in any argin) ---- //
  CdrWriter w;
  const uint8_t head[8] = {
      'G', 'I', 'O', 'P', 1, 2, static_cast<uint8_t>(HOST_LITTLE_ENDIAN ? GIOP_FLAG_LITTLE_ENDIAN : 0), GIOP_REQUEST};
  w.write_octets(head, sizeof(head));
  w.write_ulong(0);  // Message size, patched below.
  // RequestHeader_1_2 { ulong request_id; octet response_flags; octet reserved[3]; TargetAddress target;
  //                     string operation; ServiceContextList service_context; }
  w.write_ulong(request_id);
  w.write_octet(RESPONSE_FLAGS_SYNC_WITH_TARGET);
  w.write_octet(0);
  w.write_octet(0);
  w.write_octet(0);
  w.write_short(ADDR_KEY);
  w.write_octet_seq(DATABASE_KEY, std::strlen(DATABASE_KEY));
  w.write_string("command_inout");
  w.write_ulong(1);  // One service context: the code sets (CodeSetContext { ulong char_data; ulong wchar_data; }).
  w.write_ulong(IOP_CODE_SETS);
  auto e = w.begin_encapsulation();
  w.write_ulong(CODESET_ISO_8859_1);
  w.write_ulong(CODESET_UTF16);
  w.end_encapsulation(e);
  w.align(8);  // The 1.2 request body starts on an 8 octet boundary.
  w.write_string(cmd);
  argin(w);
  w.patch_ulong(8, static_cast<uint32_t>(w.position() - GIOP_HEADER_LEN));

  if (!this->send_all_(w.buffer().data(), w.buffer().size())) {
    err = errno_text("sending to the database");
    return false;
  }

  std::vector<uint8_t> msg;
  if (!this->recv_reply_(msg, err))
    return false;

  GiopHeader h;
  parse_giop_header(msg.data(), h);
  CdrReader r(msg.data(), msg.size(), h.little_endian(), 0, GIOP_HEADER_LEN);
  uint32_t status;
  if (h.minor >= 2) {
    // ReplyHeader_1_2 { ulong request_id; ReplyStatusType_1_2 reply_status; ServiceContextList; }
    uint32_t id = r.read_ulong();
    status = r.read_ulong();
    uint32_t n = r.read_seq_len(8);
    for (uint32_t i = 0; i < n && r.ok(); i++) {
      r.read_ulong();
      r.skip(r.read_seq_len(1));
    }
    if (r.ok() && r.remaining() > 0)
      r.align(8);
    if (id != request_id)
      r.fail();
  } else {
    // ReplyHeader_1_0 { ServiceContextList; ulong request_id; ReplyStatusType reply_status; }
    uint32_t n = r.read_seq_len(8);
    for (uint32_t i = 0; i < n && r.ok(); i++) {
      r.read_ulong();
      r.skip(r.read_seq_len(1));
    }
    uint32_t id = r.read_ulong();
    status = r.read_ulong();
    if (id != request_id)
      r.fail();
  }
  if (!r.ok()) {
    err = "malformed reply from the database";
    return false;
  }

  switch (status) {
    case REPLY_NO_EXCEPTION:
      if (!read_any_strings(r, out)) {
        err = std::string("unexpected reply type for ") + cmd;
        return false;
      }
      return true;
    case REPLY_USER_EXCEPTION: {
      std::string repo_id;
      r.read_string(repo_id);
      DevErrorList errors;
      if (repo_id == "IDL:Tango/DevFailed:1.0" && read_errors(r, errors) && !errors.empty()) {
        // The first error is where it originated, which says the most.
        err = std::string(cmd) + ": " + errors.front().reason + ", " + errors.front().desc;
      } else {
        err = std::string(cmd) + ": exception " + repo_id;
      }
      return false;
    }
    case REPLY_SYSTEM_EXCEPTION: {
      std::string repo_id;
      r.read_string(repo_id);
      err = std::string(cmd) + ": CORBA exception " + repo_id;
      return false;
    }
    default: {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "%s: unsupported reply status %u", cmd, static_cast<unsigned>(status));
      err = buf;
      return false;
    }
  }
}

// ======================================================================== //
//                               Registration                               //
// ======================================================================== //

static bool export_device(GiopClient &db, const DatabaseJob &job, const std::string &name, std::string &err) {
  // DbExportDevice argin: [device name, IOR, host, pid, version].
  const std::vector<std::string> argin = {
      name, TangoDevice::build_ior_for(name, job.ior_host, job.ior_port), job.export_host, "0", EXPORT_VERSION,
  };
  std::vector<std::string> out;
  return db.db_command("DbExportDevice", [&](CdrWriter &w) { write_any_string_array(w, argin); }, out, err);
}

void run_database_job(DatabaseJob &job) {
  job.ok = false;
  job.error.clear();
  job.server_defined = false;
  job.device.clear();
  job.messages.clear();

  GiopClient db(job.timeout_ms);
  if (!db.connect(job.db_host, job.db_port, job.error))
    return;

  // ---- What the database knows of this server: [device, class, device, class...] ---- //
  std::vector<std::string> list;
  if (!db.db_command(
          "DbGetDeviceClassList", [&](CdrWriter &w) { write_any_string(w, job.server_id); }, list, job.error))
    return;

  const std::string admin = "dserver/" + job.server_id;
  bool admin_found = false;
  std::vector<std::string> devices;  // Devices of our class.
  for (size_t i = 0; i + 1 < list.size(); i += 2) {
    if (iequals(list[i], admin)) {
      admin_found = true;
    } else if (iequals(list[i + 1], job.class_name)) {
      devices.push_back(list[i]);
    }
  }

  if (!job.wanted_device.empty()) {
    bool registered = false;
    for (const auto &d : devices)
      registered = registered || iequals(d, job.wanted_device);
    if (!registered) {
      // DbAddDevice argin: [server, device, class]. The database adds the admin device with it.
      std::vector<std::string> out;
      const std::vector<std::string> argin = {job.server_id, job.wanted_device, job.class_name};
      if (!db.db_command("DbAddDevice", [&](CdrWriter &w) { write_any_string_array(w, argin); }, out, job.error))
        return;
      job.messages.push_back("Added device " + job.wanted_device + " (class " + job.class_name + ", server " +
                             job.server_id + ") to the database");
      admin_found = true;
    }
    job.device = job.wanted_device;
    for (const auto &d : devices) {
      if (!iequals(d, job.wanted_device))
        job.messages.push_back("The database also lists " + d + " for this server; it is not served");
    }
  } else if (!devices.empty()) {
    job.device = devices.front();
    for (size_t i = 1; i < devices.size(); i++)
      job.messages.push_back("Only one device is served: " + devices[i] + " is ignored");
  }

  if (!admin_found && job.device.empty()) {
    job.ok = true;  // Reachable, but the server is not defined (yet).
    return;
  }

  // ---- Export: the admin device first, as cppTango does ---- //
  if (!export_device(db, job, admin, job.error))
    return;
  job.server_defined = true;
  if (!job.device.empty() && !export_device(db, job, job.device, job.error))
    return;
  job.ok = true;
}

}  // namespace esphome::tango

#endif  // USE_TANGO_DATABASE
