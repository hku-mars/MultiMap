/**
 * @file lru_cache.hpp
 * @brief Least-recently-used cache that owns heap-allocated values.
 */
#pragma once

#include <cstddef>
#include <list>
#include <utility>

#include "robin_hood.h"

namespace dalio {

/**
 * @brief LRU cache mapping @p Key to an owned pointer @p Value.
 *
 * A hash map gives O(1) lookup and a list keeps the usage order. When a new key is inserted into a full
 * cache, the least recently used entry is evicted and its value deleted. Remaining values are deleted
 * by clearAll() and by the destructor.
 */
template <typename Key, typename Value>
class LRUCache {
   public:
    using Map = robin_hood::unordered_map<Key, std::pair<Value, typename std::list<Key>::iterator>>;

    explicit LRUCache(size_t capacity) : capacity_(capacity) {}
    ~LRUCache() { clearAll(); }
    LRUCache(const LRUCache &) = delete;
    LRUCache &operator=(const LRUCache &) = delete;

    /** @brief Return the value of @p key (nullptr if absent) and mark it as most recently used. */
    Value get(const Key &key) {
        auto it = cache_map_.find(key);
        if (it == cache_map_.end()) return nullptr;
        usage_list_.splice(usage_list_.begin(), usage_list_, it->second.second);
        return it->second.first;
    }

    /** @brief Insert @p key (must not be present yet) as most recently used, evicting the LRU entry if full. */
    void insert(const Key &key, Value value) {
        if (cache_map_.size() >= capacity_) {
            auto lru = cache_map_.find(usage_list_.back());
            delete lru->second.first;
            cache_map_.erase(lru);
            usage_list_.pop_back();
        }
        usage_list_.push_front(key);
        cache_map_[key] = {value, usage_list_.begin()};
    }

    /** @brief Delete all values and empty the cache. */
    void clearAll() {
        for (auto &entry : cache_map_) delete entry.second.first;
        cache_map_.clear();
        usage_list_.clear();
    }

    /** @brief Read-only access to the entries: key -> (value, position in the usage list). */
    const Map &getCacheMap() const { return cache_map_; }

   private:
    size_t capacity_;
    std::list<Key> usage_list_;  // front = most recently used
    Map cache_map_;
};

}  // namespace dalio
