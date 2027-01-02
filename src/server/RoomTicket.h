#pragma once

#include <cstdint>
#include <string>

namespace tactics::server {

// SHA-256 / HMAC-SHA256 (raw bytes), hex and constant-time compare: just
// enough crypto for lobby-signed room tickets and the lobby<->room secret.
std::string Sha256(const std::string& data);
std::string HmacSha256(const std::string& key, const std::string& data);
std::string HexEncode(const std::string& raw);
bool ConstantTimeEqual(const std::string& a, const std::string& b);

// A lobby-issued pass that lets one player connect to one room machine for a
// short while (see docs/persistence.md, "Rooms"). Format:
// "<room>.<machine>.<expiresMs>.<nonce>.<hex hmac of the rest>"; room names and
// Fly machine ids are [A-Za-z0-9_-], so '.' never appears inside a field.
struct RoomTicket {
  std::string room;
  std::string machine;
  int64_t expiresMs = 0;  // Wall clock (ms since the epoch).
  std::string nonce;
};

std::string IssueRoomTicket(const std::string& secret, const RoomTicket& ticket);
// Checks the signature and expiry; false (with *why) for a bad, tampered or
// expired ticket. An empty secret never verifies anything.
bool VerifyRoomTicket(const std::string& secret, const std::string& text, int64_t nowMs,
                      RoomTicket* out, std::string* why);

// Wall clock in ms (ticket expiry time base).
int64_t WallClockMs();

}  // namespace tactics::server
