#pragma once

/*
  A container at the end of the mission area for data which supplements
  mission records.

  Mission records are untouched: item n lives at 4 + 15*n. Entries are
  stacked downwards from a small trailer at the very end of the area, so
  a mission with none has no overhead at all and is byte-for-byte what
  older firmware writes.

    ...| records -> free <- entries |  trailer  |   (end of area)

  Trailer, 8 bytes: magic:u32, used:u16 (bytes of entries), version:u8,
  crc8 of the previous seven bytes.

  An entry, from low to high address:

    payload[len] | crc8 | len:u8 | type:u8

  New entries go below the existing ones. The type and length are at
  the high end so the stack can be walked from the trailer down, oldest
  entry first. The CRC covers type, len and payload. Entries of types
  this code doesn't know are skipped by their length. If an entry's
  length can't be followed, the entries below it are unreachable; the
  next write finding that clears the container.

  A supplement (type 1) belongs to one mission record. Its payload is
  the item index:u16, a CRC16 of the record it was written for, and up
  to 12 bytes of data. If the record changes without the supplement
  changing, as when older firmware edits the mission, the CRCs no longer
  match and the supplement is ignored. Only that item's supplement is
  lost.
 */

#include "AP_Mission_config.h"

#include "AP_Mission_Backend.h"

#include <AP_Common/AP_Common.h>

class AP_Mission_Tail {
public:
    static constexpr uint8_t TRAILER_SIZE = 8;
    static constexpr uint8_t ENTRY_OVERHEAD = 3;
    static constexpr uint8_t MAX_PAYLOAD = 16;
    static constexpr uint8_t SUPPLEMENT_HEADER = 4;
    static constexpr uint8_t MAX_SUPPLEMENT_DATA = MAX_PAYLOAD - SUPPLEMENT_HEADER;

    enum class Type : uint8_t {
        FREE = 0,
        SUPPLEMENT = 1,
    };

    AP_Mission_Tail(AP_Mission_Backend &backend) :
        _backend(backend)
    {}

    CLASS_NO_COPY(AP_Mission_Tail);

    // read the trailer. records_end is the offset just past the last
    // mission record; a trailer which claims room records are using is
    // ignored
    void load(uint32_t records_end);

    // bytes at the end of the area which mission records may not use;
    // zero when there are no entries
    uint32_t reserved_bytes() const {
        return _used == 0 ? 0 : TRAILER_SIZE + uint32_t(_used);
    }

    // true if there are any entries
    bool empty() const { return _used == 0; }

    // find the supplement for item index. It is only returned if it was
    // written for a record with this CRC. data must have room for
    // MAX_SUPPLEMENT_DATA bytes
    bool find_supplement(uint16_t index, uint16_t record_crc, uint8_t *data, uint8_t &len) const;

    // set the supplement for item index, replacing any it has. Fails if
    // there is no room: records_end is the offset just past the last
    // mission record, including any being written
    bool set_supplement(uint16_t index, uint16_t record_crc, const uint8_t *data, uint8_t len, uint32_t records_end);

    // remove the supplement of item index, if it has one
    void drop_supplement(uint16_t index);

    // remove the supplements of item index and all after it
    void drop_from(uint16_t index);

    // forget every entry
    void clear();

private:
    AP_Mission_Backend &_backend;
    uint16_t _used;

    struct Entry {
        uint16_t pos;           // distance of the entry's top from the trailer; fixed for its life
        uint8_t type;
        uint8_t len;
        bool crc_ok;
        uint8_t payload[MAX_PAYLOAD];   // only if len <= MAX_PAYLOAD
    };

    uint32_t area_end() const { return _backend.size() - TRAILER_SIZE; }

    // result of reading the stack: CORRUPT means it can't be followed any
    // further from here, IO_ERROR that a read failed and nothing is known
    enum class Status : uint8_t {
        OK,
        CORRUPT,
        IO_ERROR,
    };

    Status read_entry(uint16_t pos, Entry &e) const;

    static uint8_t entry_crc(uint8_t type, uint8_t len, const uint8_t *payload);
    bool write_trailer(uint16_t used);
    bool append(Type type, const uint8_t *payload, uint8_t len, uint32_t records_end);
    bool write_payload(const Entry &e, const uint8_t *payload);
    bool free_entry(const Entry &e);

    // call fn for each entry, oldest first, until the stack can't be
    // followed any further
    template <typename F>
    Status walk(F fn) const {
        Entry e;
        for (uint16_t pos = 0; pos < _used; pos += e.len + ENTRY_OVERHEAD) {
            const Status status = read_entry(pos, e);
            if (status != Status::OK) {
                return status;
            }
            fn(e);
        }
        return Status::OK;
    }

    // pop free entries off the newest end of the stack
    void trim();

    // supplement payload helpers
    static bool is_supplement(const Entry &e) {
        return e.crc_ok && e.type == uint8_t(Type::SUPPLEMENT) && e.len >= SUPPLEMENT_HEADER;
    }
    static uint16_t supplement_index(const Entry &e) {
        return e.payload[0] | (uint16_t(e.payload[1]) << 8);
    }
    static uint16_t supplement_crc(const Entry &e) {
        return e.payload[2] | (uint16_t(e.payload[3]) << 8);
    }
};
