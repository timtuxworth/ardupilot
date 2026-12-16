#pragma once

// Keep the original header, home record and record stride on internal storage.
class AP_Mission_Storage {
public:
    struct Record {
        uint8_t bytes[AP_MISSION_EEPROM_COMMAND_SIZE];

        bool extended() const { return bytes[0] <= 1; }
        uint16_t id() const { return extended() ? get16(1) : bytes[0]; }
        uint16_t p1() const { return get16(extended() ? 3 : 1); }
        void pack(uint16_t command, uint16_t param, const uint8_t *content);

    private:
        uint16_t get16(uint8_t offset) const {
            uint16_t value;
            memcpy(&value, bytes + offset, sizeof(value));
            return value;
        }
    };
    static_assert(sizeof(Record) == 15, "legacy mission record changed");

    uint16_t capacity() const {
        return storage.size() < 4 ? 0 : (storage.size() - 4U) / sizeof(Record);
    }
    uint32_t version() const { return storage.read_uint32(0); }
    void set_version(uint32_t version) { storage.write_uint32(0, version); }
#if AP_SDCARD_STORAGE_ENABLED
    bool attach_file(const char *path, uint16_t kb) { return storage.attach_file(path, kb); }
#endif
    bool read(uint32_t index, Record &record) const;
    bool write(uint32_t index, const Record &record);

private:
    StorageAccess storage{StorageManager::StorageMission};
};
