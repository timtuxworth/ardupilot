#pragma once

// Keep the original header, home record and record stride on internal storage.
class AP_Mission_Storage {
public:
    struct Extension {
        float param1;
        float param3;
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
#if AP_MISSION_PAGED_STORAGE
        if (fd >= 0) {
            return file_capacity;
        }
#endif
        return storage.size() < 4 ? 0 : (storage.size() - 4U) / sizeof(Record);
    }
    bool read_version(uint32_t &version) const;
    bool set_version(uint32_t version);
#if AP_SDCARD_STORAGE_ENABLED
    bool attach_file(const char *path, uint16_t kb, uint16_t count);
#endif
    bool read(uint32_t index, Record &record) const;
    bool write(uint32_t index, const Record &record);
#if AP_MISSION_EXTENSIONS_ENABLED
    void load_extensions(uint16_t count);
    bool read_extension(uint16_t index, Extension &extension, bool &found) const;
    bool store(uint16_t index, const Record &record, uint16_t count, const Extension *extension);
    void truncate(uint16_t count);

private:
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
        uint8_t payload[sizeof(Extension)];
    };
    static_assert(sizeof(Extension) == 8, "extension payload must fit one slot");
    static_assert(sizeof(Footer) == 18 && sizeof(Entry) == 10, "extension layout changed");
    uint16_t entries;
    uint32_t records_crc;
    uint32_t entries_crc;
    uint32_t size_bytes() const;
    bool tail_read(uint32_t distance, void *data, uint16_t len) const;
    bool tail_write(uint32_t distance, const void *data, uint16_t len);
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
#if AP_MISSION_PAGED_STORAGE
    // AP_Mission serialises record access with _rsem. Writes go straight
    // through to the file, so eviction never needs a writeback.
    int fd = -1;
    uint16_t file_capacity;
    uint32_t file_size;
    static constexpr uint32_t PAGE_ITEMS = 64;
    mutable Record page[PAGE_ITEMS];
    mutable uint32_t first = UINT32_MAX;
    bool prepare_file(int file, uint32_t size, uint16_t count);
#endif
    StorageAccess storage{StorageManager::StorageMission};
};
