#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED
#include "AP_Mission.h"
#if AP_MISSION_PAGED_STORAGE
#include <AP_Filesystem/AP_Filesystem.h>
#endif

void AP_Mission_Storage::Record::pack(uint16_t command, uint16_t param, const uint8_t *content)
{
    if (command < 256) {
        bytes[0] = command;
        memcpy(bytes + 1, &param, 2);
        memcpy(bytes + 3, content, 12);
        return;
    }
    // Tag 1 selects the updated layouts handled by format_conversion().
    bytes[0] = command == MAV_CMD_NAV_SCRIPT_TIME ||
               command == MAV_CMD_VIDEO_START_CAPTURE || command == MAV_CMD_VIDEO_STOP_CAPTURE;
    memcpy(bytes + 1, &command, 2);
    memcpy(bytes + 3, &param, 2);
    memcpy(bytes + 5, content, 10);
}

// Wide records own bit 1 of Packed_Location_Option_Flags. Never interpret
// it as a default parameter here or accept a missing required p1.
static constexpr uint8_t REQUIRED_P1 = 1U << 1;

void AP_Mission_Storage::Record::pack_location16(uint16_t command, uint16_t param, const uint8_t *location)
{
    bytes[0] = 1;
    memcpy(bytes + 1, &command, 2);
    memcpy(bytes + 3, location, 12);
    bytes[3] &= ~REQUIRED_P1;
    if (param != 0) {
        bytes[3] |= REQUIRED_P1;
    }
}

bool AP_Mission_Storage::Record::unpack_location16(uint16_t &param, uint8_t *location, const Extension *extension) const
{
    if (bytes[0] != 1 || id() < 256 || ((bytes[3] & REQUIRED_P1) != 0) != (extension != nullptr)) {
        return false;
    }
    param = 0;
    if (extension != nullptr) {
        if (!isfinite(extension->param1) || extension->param1 < 1 || extension->param1 > UINT16_MAX ||
            extension->param1 > floorf(extension->param1)) {
            return false;
        }
        param = uint16_t(extension->param1);
    }
    memcpy(location, bytes + 3, 12);
    location[0] &= ~REQUIRED_P1;
    return true;
}

bool AP_Mission_Storage::read(uint32_t index, Record &record) const
{
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        if (index >= file_capacity) {
            return false;
        }
        const uint32_t start = index - index % PAGE_ITEMS;
        if (first != start) {
            first = UINT32_MAX;
            const int32_t offset = 4U + start * sizeof(Record);
            const int32_t len = MIN(PAGE_ITEMS, file_capacity - start) * sizeof(Record);
            if (AP::FS().lseek(fd, offset, SEEK_SET) != offset ||
                AP::FS().read(fd, page, len) != len) {
                return false;
            }
            first = start;
        }
        record = page[index - first];
        return true;
    }
#endif
    return index < capacity() && storage.read_block(&record, 4U + index * sizeof(record), sizeof(record));
}

bool AP_Mission_Storage::write(uint32_t index, const Record &record)
{
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        if (index >= file_capacity) {
            return false;
        }
        const int32_t offset = 4U + index * sizeof(Record);
        if (AP::FS().lseek(fd, offset, SEEK_SET) != offset ||
            AP::FS().write(fd, &record, sizeof(record)) != sizeof(record)) {
            first = UINT32_MAX;
            return false;
        }
        if (index >= first && index - first < PAGE_ITEMS) {
            page[index - first] = record;
        }
        return true;
    }
#endif
    return index < capacity() && storage.write_block(4U + index * sizeof(record), &record, sizeof(record));
}

bool AP_Mission_Storage::read_version(uint32_t &version) const
{
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        return AP::FS().lseek(fd, 0, SEEK_SET) == 0 &&
               AP::FS().read(fd, &version, sizeof(version)) == sizeof(version);
    }
#endif
    return storage.read_block(&version, 0, sizeof(version));
}

bool AP_Mission_Storage::set_version(uint32_t version)
{
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        return AP::FS().lseek(fd, 0, SEEK_SET) == 0 &&
               AP::FS().write(fd, &version, sizeof(version)) == sizeof(version) &&
               AP::FS().fsync(fd) == 0;
    }
#endif
    return storage.write_block(0, &version, sizeof(version));
}

#if AP_SDCARD_STORAGE_ENABLED
bool AP_Mission_Storage::attach_file(const char *path, uint16_t kb, uint16_t count)
{
#if AP_MISSION_ATOMIC_UPLOAD
    on_sd = true;
#endif
    if (kb <= 64) {
        return storage.attach_file(path, kb);
    }
#if AP_MISSION_PAGED_STORAGE
    // MIS_TOTAL is still signed 16-bit. Reject larger settings instead
    // of silently truncating the advertised record count.
    if (kb > 480) {
        return false;
    }
    // A missing file cannot be rebuilt from the internal area if the
    // saved count exceeds its capacity. Avoid creating an empty substitute.
    const int flags = count > capacity() ? O_RDWR : O_CREAT | O_RDWR;
    const int file = AP::FS().open(path, flags);
    if (file < 0) {
        return false;
    }
    const uint32_t size = uint32_t(kb) * 1024U;
    if (!prepare_file(file, size, count)) {
        AP::FS().close(file);
        return false;
    }
    file_size = size;
    file_capacity = (size - 4U) / sizeof(Record);
    fd = file;
    return true;
#else
    return false;
#endif
}
#endif

#if AP_MISSION_PAGED_STORAGE
bool AP_Mission_Storage::prepare_file(int file, uint32_t size, uint16_t count)
{
    auto &fs = AP::FS();
    const int32_t length = fs.lseek(file, 0, SEEK_END);
    const uint32_t required = 4U + uint32_t(count) * sizeof(Record);
    if (length < 0 || required > size) {
        return false;
    }
    // Never fill in missing commands with zeroes after a truncated write.
    if (length > 0) {
        uint32_t version;
        if (uint32_t(length) < required || fs.lseek(file, 0, SEEK_SET) != 0 ||
            fs.read(file, &version, sizeof(version)) != sizeof(version) ||
            (version != AP_MISSION_EEPROM_VERSION
#if AP_MISSION_ATOMIC_UPLOAD
             && !committed(version) && !pending(version)
#endif
            )) {
            return false;
        }
    } else if (required > storage.size()) {
        return false;
    }
    if (uint32_t(length) >= size) {
        return true;
    }
    if (fs.lseek(file, length, SEEK_SET) != length) {
        return false;
    }
    // Match attach_file's initial internal copy, reusing the cache as scratch.
    for (uint32_t pos = length; pos < size; ) {
        const uint32_t n = MIN(uint32_t(sizeof(page)), size - pos);
        memset(page, 0, sizeof(page));
        if (length == 0 && pos < storage.size() &&
            !storage.read_block(page, pos, MIN(n, storage.size() - pos))) {
            return false;
        }
        if (fs.write(file, page, n) != int32_t(n)) {
            return false;
        }
        pos += n;
    }
    return fs.fsync(file) == 0;
}
#endif

#endif // AP_MISSION_ENABLED
