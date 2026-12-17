#pragma once

#include "AP_Mission_Backend.h"
#include "AP_Mission_InternalBackend.h"
#if AP_MISSION_PAGED_STORAGE
#include "AP_Mission_FileBackend.h"
#endif // AP_MISSION_PAGED_STORAGE

// Keep the original header, home record and record stride on internal storage.
class AP_Mission_Storage {
public:
    struct Extension {
        float param1;
        float param3;
        // Keep the first block byte-compatible with loiter overlays.
        float param2;
        float param4;
        static uint8_t blocks(uint16_t command) {
            switch (command) {
            case MAV_CMD_NAV_WAYPOINT:
            case MAV_CMD_NAV_SCRIPT_TIME:
            case MAV_CMD_NAV_ATTITUDE_TIME:
            case MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
                return 2;
            default:
                return 1;
            }
        }
        static uint16_t version_for(uint16_t command) {
            switch (command) {
            case MAV_CMD_NAV_LOITER_TURNS:
            case MAV_CMD_NAV_LOITER_TIME:
                return 2;
            case MAV_CMD_NAV_WAYPOINT:
                return 3;
            case MAV_CMD_DO_GUIDED_LIMITS:
            case MAV_CMD_DO_SET_RESUME_REPEAT_DIST:
            case MAV_CMD_NAV_ALTITUDE_WAIT:
            case MAV_CMD_DO_ENGINE_CONTROL:
            case MAV_CMD_NAV_PAYLOAD_PLACE:
            case MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET:
                return 5;
            default:
                return 4;
            }
        }
        bool valid(uint16_t command, uint16_t version) const;
    };

    struct Record {
        uint8_t bytes[AP_MISSION_EEPROM_COMMAND_SIZE];

        bool extended() const { return bytes[0] <= 1; }
        uint16_t id() const { return extended() ? get16(1) : bytes[0]; }
        uint16_t p1() const { return get16(extended() ? 3 : 1); }
        void pack(uint16_t command, uint16_t param, const uint8_t *content);
        // A wide location uses the usual 16-bit ID but no inline p1.
        void pack_location16(uint16_t command, uint16_t param, const uint8_t *location);
        bool unpack_location16(uint16_t &param, uint8_t *location, const Extension *extension) const;

    private:
        uint16_t get16(uint8_t offset) const {
            uint16_t value;
            memcpy(&value, bytes + offset, sizeof(value));
            return value;
        }
    };
    static_assert(sizeof(Record) == 15, "legacy mission record changed");

    uint16_t capacity() const {
        const uint32_t size = be->size();
        return size < 4 ? 0 : (size - 4U) / sizeof(Record);
    }
    bool read_version(uint32_t &version) const;
    bool set_version(uint32_t version);
#if AP_SDCARD_STORAGE_ENABLED
    bool attach_file(const char *path, uint16_t kb, uint16_t count);
#endif
#if AP_MISSION_PAGED_STORAGE
    // IO thread: write back changes and report cache statistics
    void io_service();
#endif // AP_MISSION_PAGED_STORAGE
    bool read(uint32_t index, Record &record) const;
    bool write(uint32_t index, const Record &record);
#if AP_MISSION_EXTENSIONS_ENABLED
#if AP_MISSION_ATOMIC_UPLOAD
    struct Item {
        Record record;
        Extension value;
        bool precise;
    };
    bool commit(const Item *items, uint16_t count, AP_Int16 &total);
    bool recover(AP_Int16 &total);
    // Only Plane SITL can execute a gate. A legacy reader must not skip it.
    static constexpr uint32_t GATE_VERSION = AP_MISSION_EEPROM_VERSION | (1U << 24);
    static bool committed(uint32_t version);
    static bool pending(uint32_t version) {
        return (version & 0x00FF0000U) && committed(version & 0xFF00FFFFU);
    }
#endif
    void load_extensions(uint16_t count);
    bool read_extension(uint16_t index, Extension &extension, bool &found) const;
    bool store(uint16_t index, const Record &record, uint16_t count, const Extension *extension);
    void truncate(uint16_t count);

private:
    static constexpr uint32_t EXTENSION_MAGIC = 0x3152544C; // LTR1
    static constexpr uint16_t EXTENSION_VERSION = 5;
    struct PACKED Footer {
        uint32_t magic;
        uint16_t version;
        uint16_t items;
        uint16_t entries;
        uint32_t mission_crc;
        uint32_t crc;
    };
    struct PACKED Entry {
        uint16_t index;
        uint8_t payload[8];
        // MIS_TOTAL is signed 16-bit. Bit 15 marks a continuation.
        uint16_t item() const { return index & 0x7FFF; }
        bool continuation() const { return index & 0x8000; }
        uint16_t key() const { return (item() << 1) | unsigned(continuation()); }
        void pack(uint16_t i, const Extension &value, uint8_t block) {
            index = i | (uint16_t(block) << 15);
            memcpy(payload, reinterpret_cast<const uint8_t *>(&value) + block * sizeof(payload), sizeof(payload));
        }
    };
    static_assert(sizeof(Extension) == 16, "extension must fit two slots");
    static_assert(sizeof(Footer) == 18 && sizeof(Entry) == 10, "extension layout changed");
#if AP_MISSION_ATOMIC_UPLOAD
    struct PACKED Journal {
        uint16_t count;
        uint16_t extensions;
        uint32_t size;
        uint16_t prefix;
        uint16_t suffix;
        uint32_t crc;
        uint32_t changed() const { return front() - prefix - suffix; }
        uint32_t front() const { return count > 1 ? (count - 1U) * sizeof(Record) : 0; }
        uint32_t back() const {
            if (extensions != 0) {
                return sizeof(Footer) + extensions * sizeof(Entry);
            }
            return 4U + count * sizeof(Record) + sizeof(Footer) <= size ? sizeof(Footer) : 0;
        }
        uint32_t length() const { return front() + back(); }
        uint32_t checksum(const uint8_t *data) const;
    };
    bool on_sd;
    bool sync();
    bool journal_io(uint8_t tag, Journal &header, uint8_t *data, bool save);
    bool publish(const Journal &header, const uint8_t *data, AP_Int16 &total);
#endif
    uint16_t entries;
    uint16_t write_version;
    bool read_value(uint16_t slot, uint16_t index, Extension &value, uint8_t &blocks) const;
    uint32_t records_crc;
    uint32_t entries_crc;
    uint32_t size_bytes() const;
    bool tail_read(uint32_t distance, void *data, uint32_t len) const;
    bool tail_write(uint32_t distance, const void *data, uint32_t len);
    bool read_entry(uint16_t slot, Entry &entry) const;
    bool write_entry(uint16_t slot, const Entry &entry);
    bool find_entry(uint16_t index, uint16_t &slot, bool &found) const;
    bool scan_records(uint16_t count);
    bool scan_entries(uint16_t count);
    bool validate_entries(uint16_t version) const;
    bool save_footer(uint16_t count);
    void discard_extensions();
#endif

private:
    StorageAccess storage{StorageManager::StorageMission};
    AP_Mission_InternalBackend internal{storage};
    // where records and extensions live: internal, or the paged file
    AP_Mission_Backend *be = &internal;
#if AP_MISSION_PAGED_STORAGE
    AP_Mission_FileBackend *paged;
    class AP_Mission_FilePageIO *page_io;
    uint32_t reported_misses;
    uint32_t last_change_ms;
    bool failed_reported;
    bool prepare_file(AP_Mission_FilePageIO &io, uint32_t size, uint16_t count);
#endif // AP_MISSION_PAGED_STORAGE
};
