#pragma once

// Which My games thumbnails need drawing. GL-free so the headless scenario
// runner counts renders with the same rules the app draws by.

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include "net/GamesClient.h"

namespace tactics::ui {

class ThumbnailCache {
 public:
  // Draws at most `budget` entries that have no picture of their current state
  // (`variant` covers view settings): render(entry, &texture). A stale texture
  // is passed back in to be drawn over.
  template <typename Render>
  void Update(const std::vector<net::GamesClient::Entry>& entries, std::size_t variant, int budget,
              Render render) {
    for (const auto& entry : entries) {
      if (budget <= 0) return;
      Item& item = items_[entry.id];
      const std::size_t key = entry.stateKey ^ variant;
      if (item.drawn && item.key == key) continue;
      render(entry, &item.texture);
      item.drawn = true;
      item.key = key;
      ++renders_;
      --budget;
    }
  }
  // Forgets (and release(texture)s) games that are neither listed nor being
  // deleted: a refused delete gets its picture back.
  template <typename Release>
  void Prune(const net::GamesClient& games, Release release) {
    for (auto it = items_.begin(); it != items_.end();) {
      bool keep = games.DeletePending(it->first);
      for (const auto& entry : games.entries()) keep = keep || entry.id == it->first;
      if (keep) {
        ++it;
      } else {
        if (it->second.texture != 0) release(it->second.texture);
        it = items_.erase(it);
      }
    }
  }
  // 0 until the game has been drawn once.
  unsigned Texture(const std::string& id) const {
    const auto it = items_.find(id);
    return it == items_.end() ? 0 : it->second.texture;
  }
  int renders() const { return renders_; }  // Total since construction.

 private:
  struct Item {
    bool drawn = false;
    std::size_t key = 0;
    unsigned texture = 0;
  };
  std::map<std::string, Item> items_;
  int renders_ = 0;
};

}  // namespace tactics::ui
