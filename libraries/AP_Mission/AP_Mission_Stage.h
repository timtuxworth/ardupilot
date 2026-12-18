#pragma once

/*
  Staged mission image for replacing a large SD mission.

  The staged file has the layout of the finished mission file, so each item
  is written to its final place as it arrives and nothing but two small
  buffers is held in RAM. A header after the area is written last; the
  image is only used once that header and the image checksum verify.

    | version word | records ->  (unused)  <- entries | trailer | header |

  Header, 32 bytes, little-endian: magic:u32, format:u16, flags:u16,
  area_size:u32, count:u16, extensions:u16, image_crc:u32, 10 zero bytes,
  crc16:u16 of the previous 30 bytes. Count includes home; home is not
  part of the image.

  image_crc is a CRC32 of the summary: area_size, count, extensions,
  flags, the CRC32 of the records in index order, the CRC32 of the table
  entries in slot order and the 8 trailer bytes. Records and entries
  arrive interleaved, so each has its own running CRC.
 */

#include <AP_BoardConfig/AP_BoardConfig_config.h>
#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED && AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD

#include "AP_Mission_FileBackend.h"
#include "AP_Mission_Table.h"

class AP_Mission_Stage {
public:
    static constexpr uint32_t HEADER_SIZE = 32;
    static constexpr uint32_t BUFFER_SIZE = 512;
    static constexpr uint16_t FORMAT = 1;
    static constexpr uint16_t FLAG_GATE = 1U << 0;
    static constexpr uint16_t FLAGS_KNOWN = FLAG_GATE;

    enum class Status : uint8_t {
        NONE,     // no staged image: header absent or invalidated
        INVALID,  // a header is present but it or the image does not verify
        IO_ERROR,
        VALID,
    };

    struct Info {
        uint16_t count;
        uint16_t extensions;
        uint16_t flags;
    };

    // Marker in byte two of the version word while an image is being copied
    // into the mission file. Only SD files use it; other readers and
    // earlier builds reject a word carrying any marker.
    static constexpr uint8_t PENDING_TAG = 253;

    // where the saved mission count is kept
    class CountStore {
    public:
        virtual bool save(uint16_t count) = 0;
    };

    // Copy a verified image into the mission file. normal_version and
    // gate_version are the committed version words, gate_version being 0
    // where the build cannot run a gated mission. The marker is set first,
    // kept while records and entries are copied and the count is saved, and
    // cleared last, so a repeat after any interruption gives the same result.
    // False if the image is not valid for this file: the file is then left
    // as it was, or pending if it already was.
    static bool install(AP_Mission_PageIO &stage, AP_Mission_Backend &target, CountStore &total,
                        uint32_t normal_version, uint32_t gate_version);

    AP_Mission_Stage(AP_Mission_PageIO &io, uint32_t area_size) :
        _io(io), _area(area_size)
    {}

    CLASS_NO_COPY(AP_Mission_Stage);

    // invalidate any earlier image and make that durable
    bool begin();

    // stage item index, which must be the next one after the last. params
    // holds blocks * 8 bytes. Nothing is written if the item does not fit.
    bool add(uint16_t index, const uint8_t *record, const uint8_t *params, uint8_t blocks, uint32_t altitude_bits);

    // the index the next add() must have
    uint16_t next() const { return _next; }

    // complete the image for count items including home, then verify it
    // by reading it back
    bool finish(uint16_t count, uint16_t flags);

    // make a staged image unusable, best effort
    static bool invalidate(AP_Mission_PageIO &io, uint32_t area_size);

    // validate the staged image of an area
    static Status check(AP_Mission_PageIO &io, uint32_t area_size, Info &info);

    // bytes of a staged file
    static uint32_t file_size(uint32_t area_size) { return area_size + HEADER_SIZE; }

    // where record index and table slot live in an area of that size
    static uint32_t record_offset(uint16_t index) { return 4U + uint32_t(index) * AP_Mission_Table::RECORD_BYTES; }
    static uint32_t slot_offset(uint32_t area_size, uint16_t slot) {
        return area_size - AP_Mission_Table::TRAILER_SIZE - (uint32_t(slot) + 1U) * AP_Mission_Table::ENTRY_SIZE;
    }
    // bytes at the end of the area which records may not use
    static uint32_t reserved(uint16_t extensions) {
        return extensions == 0 ? 0 : AP_Mission_Table::TRAILER_SIZE + uint32_t(extensions) * AP_Mission_Table::ENTRY_SIZE;
    }
    // true if the area has room for the trailer beside count items
    static bool has_trailer(uint32_t area_size, uint16_t count, uint16_t extensions) {
        return extensions != 0 || record_offset(count) + AP_Mission_Table::TRAILER_SIZE <= area_size;
    }

private:
    struct PACKED Header {
        uint32_t magic;
        uint16_t format;
        uint16_t flags;
        uint32_t area_size;
        uint16_t count;
        uint16_t extensions;
        uint32_t image_crc;
        uint8_t reserved[10];
        uint16_t crc;
    };
    static_assert(sizeof(Header) == HEADER_SIZE, "staged header layout changed");

    struct PACKED Summary {
        uint32_t area_size;
        uint16_t count;
        uint16_t extensions;
        uint16_t flags;
        uint32_t record_crc;
        uint32_t slot_crc;
        uint8_t trailer[AP_Mission_Table::TRAILER_SIZE];
    };

    static constexpr uint32_t MAGIC = 0x31475453;  // "STG1"
    static constexpr uint32_t ENTRIES_PER_BUFFER = BUFFER_SIZE / AP_Mission_Table::ENTRY_SIZE;

    AP_Mission_PageIO &_io;
    uint32_t _area;
    uint16_t _next;
    uint16_t _entries;
    uint32_t _record_crc;
    uint32_t _slot_crc;
    uint16_t _record_len;
    uint16_t _slot_len;
    bool _open;
    bool _failed;
    uint8_t _records[BUFFER_SIZE];
    // slot s of the buffer is held at ENTRIES_PER_BUFFER - 1 - s, so the
    // buffer is in address order
    uint8_t _slots[ENTRIES_PER_BUFFER * AP_Mission_Table::ENTRY_SIZE];

    bool flush_records();
    bool flush_slots();
    bool write_trailer(uint16_t count, uint8_t *trailer);
    static void summarise(Summary &s, uint32_t area_size, uint16_t count, uint16_t extensions, uint16_t flags,
                          uint32_t record_crc, uint32_t slot_crc, const uint8_t *trailer);
    static uint16_t header_crc(const Header &h);
    static bool read_image(AP_Mission_PageIO &io, uint32_t area_size, uint16_t count, uint16_t extensions,
                           uint16_t flags, uint32_t &image_crc);
};

#endif  // AP_MISSION_ENABLED && AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD
