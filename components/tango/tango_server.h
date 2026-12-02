#pragma once
// ESPHome component: serves one Tango device, and the admin device of its server,
// over CORBA/GIOP (IIOP) on a TCP port.
//
// Clients reach it without a Tango database:
//   tango://<esp-ip>:<port>/<domain>/<family>/<member>#dbase=no
// or by name, when a database is configured (ESP32): the node then registers and
// exports itself like any Tango device server, so that it can be defined with
// Jive's server wizard or tango_admin.

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/components/socket/socket.h"

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif

#include "tango_device.h"
#include "tango_database.h"

namespace esphome::tango {

class TangoServer final : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  // ---- Configuration (called from the generated code) ---- //
  void set_port(uint16_t port) { this->port_ = port; }
  void set_device_name(const std::string &name) {
    this->device_.set_name(name);
    this->configured_device_ = name;
  }
  void set_device_class(const std::string &class_name) {
    this->device_.set_class_name(class_name);
    this->class_name_ = class_name;
  }
  void set_server_id(const std::string &server_id) {
    this->device_.set_server_id(server_id);
    this->server_id_ = server_id;
  }
  void set_description(const std::string &description) { this->device_.set_description(description); }
  void set_max_clients(uint8_t max_clients) { this->max_clients_ = max_clients; }
  void set_max_message_size(uint32_t max_message_size) { this->max_message_size_ = max_message_size; }
  void set_idle_timeout(uint32_t idle_timeout_ms) { this->idle_timeout_ms_ = idle_timeout_ms; }
#ifdef USE_TANGO_DATABASE
  void set_database(const std::string &host, uint16_t port, uint32_t retry_interval_ms) {
    this->db_host_ = host;
    this->db_port_ = port;
    this->db_retry_interval_ms_ = retry_interval_ms;
  }
#endif

#ifdef USE_SENSOR
  void add_sensor(sensor::Sensor *entity, const std::string &name, const std::string &label,
                  const std::string &description, const std::string &unit, const std::string &format);
#endif
#ifdef USE_BINARY_SENSOR
  void add_binary_sensor(binary_sensor::BinarySensor *entity, const std::string &name, const std::string &label,
                         const std::string &description);
#endif
#ifdef USE_SWITCH
  void add_switch(switch_::Switch *entity, const std::string &name, const std::string &label,
                  const std::string &description);
#endif
#ifdef USE_NUMBER
  void add_number(number::Number *entity, const std::string &name, const std::string &label,
                  const std::string &description, const std::string &unit, const std::string &format);
#endif
#ifdef USE_TEXT_SENSOR
  void add_text_sensor(text_sensor::TextSensor *entity, const std::string &name, const std::string &label,
                       const std::string &description);
#endif
#ifdef USE_BUTTON
  void add_button(button::Button *entity, const std::string &name, const std::string &description);
#endif

  // ---- Runtime API (usable from lambdas) ---- //
  void set_state(DevState state) { this->device_.set_state(state); }
  DevState get_state() const { return this->device_.get_state(); }
  void set_status(const std::string &status) { this->device_.set_status(status); }
  /// Add an attribute or a command defined in C++ (call before or during setup).
  bool add_attribute(const TangoAttribute &attr);
  bool add_command(const TangoCommand &cmd);
  TangoDevice &device() { return this->device_; }
  /// The admin device dserver/<server id>.
  TangoDevice &admin_device() { return this->admin_; }
  /// The IOR of the device, empty until the network has an address (and, with a
  /// database, until the device name is known).
  const std::string &get_ior() const { return this->ior_; }
#ifdef USE_TANGO_DATABASE
  /// True once the device has been exported to the database.
  bool is_exported() const { return this->db_exported_; }
  /// Register and export again (what the admin command RestartServer does).
  void request_database_sync();
#endif

 protected:
  struct Client {
    std::unique_ptr<socket::Socket> sock;
    std::unique_ptr<GiopConnection> conn;
    std::vector<uint8_t> tx;
    size_t tx_off{0};
    uint32_t last_activity{0};
    bool closing{false};  // Close once tx is flushed.
  };

  void accept_clients_();
  /// Returns false when the client must be dropped now.
  bool service_client_(Client &client, uint32_t now);
  bool flush_(Client &client);
  void close_orderly_(Client &client);
  void update_ior_();
  /// Rebuild the IOR and the list of served devices after the device name or address changed.
  void refresh_identity_();
  void setup_admin_device_();
#ifdef USE_TANGO_DATABASE
  void loop_database_(uint32_t now);
  bool start_database_job_();
  void apply_database_job_(uint32_t now);
  static void database_task_(void *arg);
#endif

  TangoDevice device_;
  TangoDevice admin_;
  DeviceList served_;  // Devices answered on the port (routed by object key).
  std::string server_id_{"ESPHome/esphome"};
  std::string class_name_{"ESPHome"};
  std::string configured_device_;  // From YAML; empty: from the database.
  uint16_t port_{10000};
  uint8_t max_clients_{4};
  uint32_t max_message_size_{16384};
  uint32_t idle_timeout_ms_{0};

  std::unique_ptr<socket::ListenSocket> listen_socket_;
  std::vector<std::unique_ptr<Client>> clients_;
  std::vector<std::function<void()>> deferred_;  // Runs in setup(), once entities are configured.
  std::string ior_;
  std::string ior_host_;
  uint32_t last_ior_check_{0};

#ifdef USE_TANGO_DATABASE
  // What the registration task last reported (to log changes only).
  enum class DbStatus : uint8_t { UNKNOWN, ERROR, SERVER_UNDEFINED, NO_DEVICE, EXPORTED };

  std::string db_host_;
  uint16_t db_port_{10000};
  uint32_t db_retry_interval_ms_{10000};
  // The job is handed to the task and read back only once `db_done_` is set.
  std::unique_ptr<DatabaseJob> db_job_;
  std::atomic<bool> db_done_{false};
  bool db_running_{false};
  bool db_pending_{true};        // A registration run is needed.
  bool db_rerun_{false};         // Asked again while a run was in progress.
  uint32_t db_next_attempt_{0};  // millis() of the next attempt.
  DbStatus db_status_{DbStatus::UNKNOWN};
  std::string db_last_error_;
  bool db_exported_{false};
#endif
};

}  // namespace esphome::tango
