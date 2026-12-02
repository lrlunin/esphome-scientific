#pragma once
// Tango database client: registers and exports the served devices in a Tango
// database (the DataBaseds device server found at TANGO_HOST).
//
// This is what a cppTango device server does at start-up: look its devices up with
// DbGetDeviceClassList and export them with DbExportDevice, so that clients
// resolve them by name. The calls are blocking (BSD sockets with timeouts), so
// TangoServer runs them in a task of their own, never in the ESPHome loop.
//
// The database is a Tango device reached as the CORBA object "database" on
// host:port (corbaloc:iiop:host:port/database); its commands are invoked with
// the IDL operation command_inout.

#include "esphome/core/defines.h"

#ifdef USE_TANGO_DATABASE

#include <cstdint>
#include <string>
#include <vector>

namespace esphome::tango {

/// One registration run: the inputs are set by TangoServer, the outputs by run_database_job().
/// Nothing in it is shared with the rest of the component while the run lasts.
struct DatabaseJob {
  // ---- Inputs ---- //
  std::string db_host;
  uint16_t db_port{10000};
  uint32_t timeout_ms{5000};
  std::string server_id;      // "<executable>/<instance>"
  std::string class_name;     // Tango class of the served device.
  std::string wanted_device;  // Device configured in YAML: registered when missing. Empty: taken from the database.
  std::string export_host;    // Host name stored with the exported devices.
  std::string ior_host;       // Address in the exported IORs.
  uint16_t ior_port{10000};

  // ---- Outputs ---- //
  bool ok{false};  // false: the database could not be used, see `error`.
  std::string error;
  bool server_defined{false};         // The server (its admin device) is in the database and was exported.
  std::string device;                 // Device exported and to be served; empty when the database has none yet.
  std::vector<std::string> messages;  // What was done, to be logged by the caller.
};

/// Talk to the database (blocking, at most a few timeouts long).
void run_database_job(DatabaseJob &job);

}  // namespace esphome::tango

#endif  // USE_TANGO_DATABASE
