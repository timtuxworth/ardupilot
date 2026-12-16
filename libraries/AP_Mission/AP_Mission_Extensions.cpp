#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
#include "AP_Mission.h"
#include <AP_Math/crc.h>
#include <GCS_MAVLink/GCS.h>
#if AP_MISSION_PAGED_STORAGE
#include <AP_Filesystem/AP_Filesystem.h>
#endif

static uint32_t extend_crc(uint32_t crc, const void *data, uint32_t len)
{
    return crc_crc32(crc, static_cast<const uint8_t *>(data), len);
}

uint32_t AP_Mission_Storage::size_bytes() const
{
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        return file_size;
    }
#endif
    return storage.size();
}

// Distances are measured backwards from the end of the selected storage area.
bool AP_Mission_Storage::tail_read(uint32_t distance, void *data, uint32_t len) const
{
    if (distance < len || distance > size_bytes()) {
        return false;
    }
    const int32_t pos = size_bytes() - distance;
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        return AP::FS().lseek(fd, pos, SEEK_SET) == pos && AP::FS().read(fd, data, len) == int32_t(len);
    }
#endif
    return storage.read_block(data, pos, len);
}

bool AP_Mission_Storage::tail_write(uint32_t distance, const void *data, uint32_t len)
{
    if (distance < len || distance > size_bytes()) {
        return false;
    }
    const int32_t pos = size_bytes() - distance;
#if AP_MISSION_PAGED_STORAGE
    if (fd >= 0) {
        return AP::FS().lseek(fd, pos, SEEK_SET) == pos && AP::FS().write(fd, data, len) == int32_t(len);
    }
#endif
    return storage.write_block(pos, data, len);
}

bool AP_Mission_Storage::read_entry(uint16_t slot, Entry &entry) const
{
    return tail_read(sizeof(Footer) + (slot + 1U) * sizeof(Entry), &entry, sizeof(entry));
}

bool AP_Mission_Storage::write_entry(uint16_t slot, const Entry &entry)
{
    return tail_write(sizeof(Footer) + (slot + 1U) * sizeof(Entry), &entry, sizeof(entry));
}

// Entries are in increasing mission index order, starting nearest the footer.
bool AP_Mission_Storage::find_entry(uint16_t index, uint16_t &slot, bool &found) const
{
    slot = 0;
    found = false;
    uint16_t end = entries;
    while (slot < end) {
        const uint16_t mid = slot + (end - slot) / 2;
        Entry entry;
        if (!read_entry(mid, entry)) {
            return false;
        }
        if (entry.key() == 2U * index) {
            slot = mid;
            found = true;
            break;
        }
        if (entry.key() < 2U * index) {
            slot = mid + 1;
        } else {
            end = mid;
        }
    }
    return true;
}

bool AP_Mission_Storage::read_extension(uint16_t index, Extension &extension, bool &found) const
{
    uint16_t slot;
    if (!find_entry(index, slot, found)) {
        return false;
    }
    uint8_t blocks;
    return !found || read_value(slot, index, extension, blocks);
}

bool AP_Mission_Storage::read_value(uint16_t slot, uint16_t index, Extension &value, uint8_t &blocks) const
{
    Entry entry;
    if (!read_entry(slot, entry) || entry.index != index) {
        return false;
    }
    value = {};
    memcpy(&value, entry.payload, sizeof(entry.payload));
    blocks = 1;
    if (slot + 1U < entries) {
        if (!read_entry(slot + 1, entry)) {
            return false;
        }
        if (entry.continuation()) {
            if (entry.item() != index) {
                return false;
            }
            memcpy(reinterpret_cast<uint8_t *>(&value) + sizeof(entry.payload), entry.payload, sizeof(entry.payload));
            blocks++;
        }
    }
    return true;
}

bool AP_Mission_Storage::scan_records(uint16_t count)
{
    // Home is refreshed independently of the mission.
    records_crc = 0;
    for (uint16_t i = 1; i < count; i++) {
        Record record;
        if (!read(i, record)) {
            return false;
        }
        records_crc = extend_crc(records_crc, &record, sizeof(record));
    }
    return true;
}

bool AP_Mission_Storage::scan_entries(uint16_t count)
{
    entries_crc = 0;
    write_version = 2;
    uint16_t previous = 0;
    for (uint16_t i = 0; i < entries; i++) {
        Entry entry;
        if (!read_entry(i, entry) || !entry.item() || entry.item() >= count || entry.key() <= previous ||
            (entry.continuation() && entry.key() != previous + 1U)) {
            return false;
        }
        if (!entry.continuation()) {
            Record record;
            if (!read(entry.item(), record)) {
                return false;
            }
            write_version = MAX(write_version, Extension::version_for(record.id()));
        }
        previous = entry.key();
        entries_crc = extend_crc(entries_crc, &entry, sizeof(entry));
    }
    return true;
}

// The command ID in the CRC-protected base record selects the codec.
// Validate only after checking both CRCs so an edit can retire stale data.
bool AP_Mission_Storage::validate_entries(uint16_t version) const
{
    for (uint16_t i = 0; i < entries; i++) {
        Entry entry;
        Record record;
        if (!read_entry(i, entry) || !read(entry.index, record)) {
            return false;
        }
        Extension value;
        uint8_t blocks;
        if (!read_value(i, entry.index, value, blocks) || blocks != Extension::blocks(record.id()) ||
            !value.valid(record.id(), version)) {
            return false;
        }
        i += blocks - 1;
    }
    return true;
}

void AP_Mission_Storage::discard_extensions()
{
    entries = 0;
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: using legacy mission precision");
}

void AP_Mission_Storage::load_extensions(uint16_t count)
{
    entries = 0;
    Footer footer;
    const uint32_t used = 4U + count * sizeof(Record);
    if (used + sizeof(footer) > size_bytes() ||
        !tail_read(sizeof(footer), &footer, sizeof(footer)) || footer.magic != EXTENSION_MAGIC) {
        return;
    }
    entries = footer.entries;
    if (footer.version == 0 || footer.version > EXTENSION_VERSION || entries == 0 ||
        entries >= 2U * footer.items ||
        used + sizeof(footer) + entries * sizeof(Entry) > size_bytes() ||
        !scan_entries(footer.items) || footer.crc != extend_crc(entries_crc, &footer, offsetof(Footer, crc)) ||
        !scan_records(count)) {
        discard_extensions();
        return;
    }
    if (footer.items != count || footer.mission_crc != extend_crc(records_crc, &count, sizeof(count))) {
        // After observing an edit, restoring the original legacy bytes must
        // not resurrect stale precision. Only clear a verified footer that
        // lies entirely outside the active mission.
        discard_extensions();
        if (!save_footer(count)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: stale footer write failed");
        }
    } else if (!validate_entries(footer.version)) {
        discard_extensions();
    }
}

bool AP_Mission_Storage::save_footer(uint16_t count)
{
    if (entries == 0) {
        const uint32_t clear = 0;
        return tail_write(sizeof(Footer), &clear, sizeof(clear));
    }
    Footer footer {EXTENSION_MAGIC, write_version, count, entries,
                   extend_crc(records_crc, &count, sizeof(count)), 0};
    footer.crc = extend_crc(entries_crc, &footer, offsetof(Footer, crc));
    return tail_write(sizeof(footer), &footer, sizeof(footer));
}

bool AP_Mission_Storage::store(uint16_t index, const Record &record, uint16_t count, const Extension *extension)
{
    if (extension != nullptr && !extension->valid(record.id(), EXTENSION_VERSION)) {
        return false;
    }
    if (index == 0 || (entries == 0 && extension == nullptr)) {
        return write(index, record);
    }
    const bool append = index == count;
    const uint16_t new_count = count + unsigned(append);
    uint16_t slot = entries;
    bool found = false;
    if (!append && !find_entry(index, slot, found)) {
        return false;
    }
    uint8_t old_blocks = 0;
    Extension old_value;
    if (found && !read_value(slot, index, old_value, old_blocks)) {
        return false;
    }
    const uint8_t blocks = extension ? Extension::blocks(record.id()) : 0;
    const uint16_t needed = entries - old_blocks + blocks;
    const uint32_t end = 4U + new_count * sizeof(Record);
    if (needed > 0 && end + sizeof(Footer) + needed * sizeof(Entry) > size_bytes()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Mission: no space for extension");
        return false;
    }
    if (!write(index, record)) {
        return false;
    }
    // Sequential uploads extend the two running CRCs in constant time.
    // Only the first extension and random edits need a fresh mission scan.
    const bool incremental = append && entries != 0;
    if (incremental) {
        records_crc = extend_crc(records_crc, &record, sizeof(record));
    } else if (needed != 0 && !scan_records(new_count)) {
        discard_extensions();
        return false;
    }
    Entry tmp;
    if (needed > entries) {
        for (uint16_t i = entries; i > slot + old_blocks; i--) {
            if (!read_entry(i - 1, tmp) || !write_entry(i - 1 + blocks - old_blocks, tmp)) {
                discard_extensions();
                return false;
            }
        }
    } else if (needed < entries) {
        for (uint16_t i = slot + blocks; i < needed; i++) {
            if (!read_entry(i + old_blocks - blocks, tmp) || !write_entry(i, tmp)) {
                discard_extensions();
                return false;
            }
        }
    }
    for (uint8_t block = 0; block < blocks; block++) {
        Entry entry;
        entry.pack(index, *extension, block);
        if (!write_entry(slot + block, entry)) {
            discard_extensions();
            return false;
        }
        if (incremental) {
            write_version = MAX(write_version, Extension::version_for(record.id()));
            entries_crc = extend_crc(entries_crc, &entry, sizeof(entry));
        }
    }
    entries = needed;
    if ((!incremental && !scan_entries(new_count)) || !save_footer(new_count)) {
        discard_extensions();
        return false;
    }
    return true;
}

void AP_Mission_Storage::truncate(uint16_t count)
{
    if (entries == 0) {
        return;
    }
    bool found;
    uint16_t keep;
    if (!find_entry(count, keep, found)) {
        discard_extensions();
        return;
    }
    entries = keep;
    if ((entries != 0 && (!scan_records(count) || !scan_entries(count))) || !save_footer(count)) {
        discard_extensions();
    }
}
#endif // AP_MISSION_ENABLED && AP_MISSION_EXTENSIONS_ENABLED
