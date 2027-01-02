#pragma once

#include <memory>
#include <string>
#include <vector>

namespace tactics::server {

// One room machine as the lobby knows it.
struct RoomMachine {
  std::string id;         // Fly machine id (instance id for fly-replay).
  std::string room;       // Room code it was started for (machine metadata).
  std::string state;      // Machines API state ("started", "stopped", ...).
  std::string url;        // http://host:port the lobby uses to reach it (6PN).
  std::string clientUrl;  // ws://... players connect to directly; "" = via fly-replay.
};

// Starts and stops the machines that run rooms (docs/persistence.md, "Rooms").
// Every call blocks (HTTP), so the lobby only calls it from its worker thread.
class RoomLauncher {
 public:
  virtual ~RoomLauncher() = default;
  // Creates and boots a machine for `room`, returning once it answers /health.
  virtual bool Start(const std::string& room, RoomMachine* out, std::string* error) = 0;
  // Machine is started and its room server answers /health.
  virtual bool Alive(const RoomMachine& machine) = 0;
  // Destroys the machine (it holds no data: the lobby has every write).
  virtual void Stop(const RoomMachine& machine) = 0;
  // Every machine in the rooms app (used to adopt rooms after a lobby
  // restart and to destroy leftovers).
  virtual bool List(std::vector<RoomMachine>* out, std::string* error) = 0;
};

// The Fly Machines API (plain HTTP on the private network,
// http://_api.internal:4280; a fake in tests). Machines run the lobby's own
// image in room mode.
struct MachinesConfig {
  std::string apiUrl = "http://_api.internal:4280";
  std::string app;    // Rooms app, e.g. tbgwaf-rooms.
  std::string token;  // Deploy token of the rooms app ("FlyV1 ..." or a bearer token).
  std::string image;  // Image to boot (the lobby's own, FLY_IMAGE_REF).
  std::string region = "iad";
  int memoryMb = 1024;
  // How the lobby reaches a machine; {id}, {app} and {private_ip} are
  // substituted. Default: the machine's 6PN DNS name.
  std::string roomUrlTemplate = "http://{id}.vm.{app}.internal:8080";
  // Non-empty: players connect to the machine directly at this URL (tests,
  // local runs) instead of through fly-replay on the lobby.
  std::string clientUrlTemplate;
  // Passed to the room in its environment (TBGWAF_* variables).
  std::vector<std::pair<std::string, std::string>> env;
  int startTimeoutS = 60;
};

std::unique_ptr<RoomLauncher> MakeMachinesLauncher(MachinesConfig config);

}  // namespace tactics::server
