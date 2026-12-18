#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED && AP_MISSION_ATOMIC_UPLOAD
#include "AP_Mission.h"
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/crc.h>
#if AP_MISSION_PAGED_STORAGE
#include "AP_Mission_FilePageIO.h"
#endif // AP_MISSION_PAGED_STORAGE
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

// Byte two marks pending writes. Legacy firmware rejects an
// unfinished installation. Values 1..252 locate an internal redo journal;
// 253 is a staged SD install (AP_Mission_Stage).
static constexpr uint8_t IN_PLACE = 254;
static constexpr uint8_t SD_FILE = 255;
static constexpr uint32_t ALIGNMENT = 64;
static constexpr uint32_t FIRST_CMD = 4 + AP_MISSION_EEPROM_COMMAND_SIZE;

bool AP_Mission_Storage::committed(uint32_t version)
{
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    if (version == GATE_VERSION) {
        return true;
    }
#endif
    return version == AP_MISSION_EEPROM_VERSION;
}

bool AP_Mission::begin_upload(uint16_t count, bool partial)
{
    WITH_SEMAPHORE(_rsem);
    if (upload != nullptr || !_commands_max || count > _commands_max
#if AP_MISSION_PAGED_STORAGE
        || _storage.staging()
#endif // AP_MISSION_PAGED_STORAGE
        ) {
        return false;
    }
#if AP_MISSION_PAGED_STORAGE
    // A replacement of a paged SD mission streams to a staged file. A
    // partial one copies the items it does not change from the old file.
    if (count >= 1 && _storage.stage_begin()) {
        upload_limit = count + unsigned(partial && count < _commands_max);
        upload_size = partial ? count : 0;
        upload_existing = count;
        upload_partial = partial;
        return true;
    }
#endif // AP_MISSION_PAGED_STORAGE
    upload_limit = count + unsigned(partial && count < _commands_max);
    upload = NEW_NOTHROW AP_Mission_Storage::Item[MAX(1U, upload_limit)];
    if (upload == nullptr) {
        return false;
    }
    upload_size = partial ? count : 0;
    for (uint16_t i = 1; i < upload_size; i++) {
        auto &item = upload[i];
        if (!_storage.read(i, item.record) || !_storage.read_extension(i, item.record, item.value, item.precise, item.altitude_bits)) {
            cancel_upload();
            return false;
        }
    }
    return true;
}

bool AP_Mission::stage_cmd(const Mission_Command &cmd)
{
    const uint16_t i = cmd.index;
#if AP_MISSION_PAGED_STORAGE
    if (_storage.staging()) {
        if (i >= upload_limit || (upload_partial ? i > upload_size : i != upload_size)) {
            return false;
        }
        if (i != 0) {
            // items before this one which the upload does not change
            const auto record = pack_record(cmd);
            if (!stage_existing(i) ||
                !_storage.stage_item(i, record, cmd.has_extension ? &cmd.extension : nullptr, cmd.wire_altitude_bits())) {
                return false;
            }
        }
        if (i == upload_size) {
            upload_size++;
        }
        return true;
    }
#endif // AP_MISSION_PAGED_STORAGE
    if (!upload || i > upload_size || i >= upload_limit) {
        return false;
    }
    if (i != 0) {
        auto &item = upload[i];
        item.record = pack_record(cmd);
        item.altitude_bits = cmd.wire_altitude_bits();
        item.precise = cmd.has_extension;
        if (item.precise) {
            item.value = cmd.extension;
        }
    }
    if (i == upload_size) {
        upload_size++;
    }
    return true;
}

// copy unchanged items from the mission file up to, not including, index
bool AP_Mission::stage_existing(uint16_t index)
{
    for (uint16_t i = _storage.staged_next(); i < index; i++) {
        AP_Mission_Storage::Record record;
        AP_Mission_Storage::Extension value;
        bool precise;
        uint32_t altitude_bits;
        if (i >= upload_existing || !_storage.read(i, record) ||
            !_storage.read_extension(i, record, value, precise, altitude_bits) ||
            !_storage.stage_item(i, record, precise ? &value : nullptr, altitude_bits)) {
            return false;
        }
    }
    return _storage.staged_next() == index;
}

void AP_Mission::cancel_upload()
{
#if AP_MISSION_PAGED_STORAGE
    _storage.stage_cancel();
#endif // AP_MISSION_PAGED_STORAGE
    delete[] upload;
    upload = nullptr;
    upload_size = 0;
}

bool AP_Mission::commit_upload()
{
    WITH_SEMAPHORE(_rsem);
#if AP_MISSION_PAGED_STORAGE
    // the items after a partial update are unchanged
    const bool streamed = _storage.staging();
    if (streamed && !stage_existing(upload_size)) {
        cancel_upload();
        return false;
    }
#else
    const bool streamed = false;
#endif // AP_MISSION_PAGED_STORAGE
    if (streamed ? !_storage.stage_commit(upload_size, _cmd_total) : (!upload || !_storage.commit(upload, upload_size, _cmd_total))) {
        uint32_t version;
        if (!_storage.read_version(version) || !AP_Mission_Storage::committed(version)) {
            _commands_max = 0;
            _cmd_total.set(0);
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission commit failed, reboot required");
        }
        return false;
    }
    _storage.load_extensions(upload_size);
    _index.reset();
    _last_change_time_ms = AP_HAL::millis();
    return true;
}

bool AP_Mission_Storage::sync()
{
    return be->flush();
}

uint32_t AP_Mission_Storage::Journal::checksum(const uint8_t *data) const
{
    const uint32_t seed = crc_crc32(0, reinterpret_cast<const uint8_t *>(this), offsetof(Journal, crc));
    return crc_crc32(seed, data, length());
}

// Read back the durable journal before marking the live image pending.
// The caller allocates a full storage-sized buffer for recovery.
bool AP_Mission_Storage::journal_io(uint8_t tag, Journal &header, uint8_t *data, bool save)
{
    const uint32_t pos = tag * ALIGNMENT;
    const uint32_t size = size_bytes();
    const auto valid = [&]() {
        return header.size == size && header.count <= capacity() &&
               header.extensions < MAX(1U, 3U * header.count) && FIRST_CMD + header.length() <= size &&
               uint32_t(header.prefix) + header.suffix <= header.front() &&
               (!on_sd || (!header.prefix && !header.suffix)) &&
               (on_sd || (pos >= FIRST_CMD + header.front() &&
                          pos + sizeof(header) + header.changed() + header.back() <= size - header.back()));
    };
    const Journal expected = header;
    if (on_sd) {
        auto &fs = AP::FS();
        const int file = fs.open(AP_MISSION_SDCARD_FILENAME ".redo", save ? O_RDWR | O_CREAT | O_TRUNC : O_RDONLY);
        if (file < 0) {
            return false;
        }
        const bool ok = (!save || (fs.write(file, &header, sizeof(header)) == sizeof(header) &&
                                   fs.write(file, data, header.length()) == int32_t(header.length()) &&
                                   fs.fsync(file) == 0 && fs.lseek(file, 0, SEEK_SET) == 0)) &&
                        fs.read(file, &header, sizeof(header)) == sizeof(header) && valid() &&
                        (!save || memcmp(&expected, &header, sizeof(header)) == 0) &&
                        fs.read(file, data, header.length()) == int32_t(header.length());
        if (fs.close(file) != 0 || !ok) {
            return false;
        }
    } else {
        const uint32_t start = pos + sizeof(header);
        if (save && (!valid() || !storage.write_block(pos, &header, sizeof(header)) ||
                     (header.changed() && !storage.write_block(start, data + header.prefix, header.changed())) ||
                     (header.back() && !storage.write_block(start + header.changed(), data + header.front(), header.back())) ||
                     !sync())) {
            return false;
        }
        // Reconstruct the complete target, including unchanged records. Its
        // checksum also protects against applying a delta to the wrong base.
        if (start > size || !storage.read_block(&header, pos, sizeof(header)) || !valid() ||
            (save && memcmp(&expected, &header, sizeof(header)) != 0) ||
            (header.front() && !storage.read_block(data, FIRST_CMD, header.front())) ||
            (header.changed() && !storage.read_block(data + header.prefix, start, header.changed())) ||
            (header.back() && !storage.read_block(data + header.front(), start + header.changed(), header.back()))) {
            return false;
        }
    }
    return header.crc == header.checksum(data);
}

static bool save_count(AP_Int16 &total, uint16_t count)
{
    total.set(count);
    total.save_sync(true, false);
    return hal.storage->sync() && total.load() && total.get() == count;
}

bool AP_Mission_Storage::publish(const Journal &header, const uint8_t *data, AP_Int16 &total)
{
    if ((header.changed() && !tail_write(size_bytes() - FIRST_CMD - header.prefix,
                                         data + header.prefix, header.changed())) ||
        (header.back() && !tail_write(header.back(), data + header.front(), header.back())) ||
        !sync() || !save_count(total, header.count)) {
        return false;
    }
    uint32_t target = AP_MISSION_EEPROM_VERSION;
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    // Recovery has the same reconstructed record image as a normal commit.
    for (uint32_t offset = 0; offset < header.front(); offset += sizeof(Record)) {
        Record record;
        memcpy(&record, data + offset, sizeof(record));
        if (record.id() == MAV_CMD_CONDITION_GATE) {
            target = GATE_VERSION;
            break;
        }
    }
    // Change the compatibility byte while the pending byte is still set.
    uint32_t marker;
    if (!read_version(marker) || !pending(marker)) {
        return false;
    }
    const uint32_t next = target | (marker & 0x00FF0000U);
    if (marker != next && (!set_version(next) || !sync())) {
        return false;
    }
#endif
    return set_version(target) && sync();
}

#if AP_MISSION_PAGED_STORAGE
namespace {
class TotalStore final : public AP_Mission_Stage::CountStore {
public:
    explicit TotalStore(AP_Int16 &total) : _total(total) {}
    bool save(uint16_t count) override { return save_count(_total, count); }
private:
    AP_Int16 &_total;
};
}

bool AP_Mission_Storage::install_staged(AP_Mission_PageIO &stage, AP_Int16 &total)
{
    if (paged == nullptr) {
        return false;
    }
    TotalStore store(total);
#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    const uint32_t gate = GATE_VERSION;
#else
    const uint32_t gate = 0;
#endif
    return AP_Mission_Stage::install(stage, *paged, store, AP_MISSION_EEPROM_VERSION, gate);
}
#endif // AP_MISSION_PAGED_STORAGE

bool AP_Mission_Storage::stage_begin()
{
    if (paged == nullptr || !on_sd || stager != nullptr) {
        return false;
    }
    auto *io = NEW_NOTHROW AP_Mission_FilePageIO;
    if (io == nullptr || !io->open(AP_MISSION_SDCARD_FILENAME ".new", true)) {
        delete io;
        return false;
    }
    auto *stage = NEW_NOTHROW AP_Mission_Stage(*io, size_bytes());
    if (stage == nullptr || !stage->begin()) {
        delete stage;
        delete io;
        return false;
    }
    stage_io = io;
    stager = stage;
    stage_flags = 0;
    return true;
}

bool AP_Mission_Storage::stage_item(uint16_t index, const Record &record, const Extension *extension, uint32_t altitude_bits)
{
    if (stager == nullptr || (extension != nullptr && !extension->valid(record.id(), EXTENSION_VERSION))) {
        return false;
    }
    if (record.id() == MAV_CMD_CONDITION_GATE) {
        stage_flags |= AP_Mission_Stage::FLAG_GATE;
    }
    const uint8_t blocks = extension != nullptr ? extension->required_blocks(record.id()) : 0;
    return stager->add(index, record.bytes, reinterpret_cast<const uint8_t *>(extension), blocks, altitude_bits);
}

bool AP_Mission_Storage::stage_commit(uint16_t count, AP_Int16 &total)
{
    if (stager == nullptr || !stager->finish(count, stage_flags) || !install_staged(*stage_io, total)) {
        return false;
    }
    AP_Mission_Stage::invalidate(*stage_io, size_bytes());
    return true;
}

void AP_Mission_Storage::stage_cancel()
{
    delete stager;
    delete stage_io;
    stager = nullptr;
    stage_io = nullptr;
}

bool AP_Mission_Storage::recover(AP_Int16 &total)
{
    uint32_t version;
    if (!read_version(version)) {
        return false;
    }
    if (!pending(version)) {
        return true;
    }
    const uint8_t tag = version >> 16;
#if AP_MISSION_PAGED_STORAGE
    if (tag == AP_Mission_Stage::PENDING_TAG) {
        // A staged install is repeated from its image, or the mission stays
        // unavailable and pending: no older copy is brought back.
        AP_Mission_FilePageIO stage;
        if (!on_sd || !stage.open(AP_MISSION_SDCARD_FILENAME ".new", false) || !install_staged(stage, total)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission install incomplete, re-upload required");
            return false;
        }
        AP_Mission_Stage::invalidate(stage, size_bytes());
        return true;
    }
#endif // AP_MISSION_PAGED_STORAGE
    if (tag == IN_PLACE && !on_sd) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Mission interrupted, re-upload required");
        return save_count(total, 0) && set_version(AP_MISSION_EEPROM_VERSION) && sync();
    }
    if ((tag == SD_FILE) != on_sd) {
        return false;
    }
    Journal header {};
    auto *data = NEW_NOTHROW uint8_t[size_bytes()];
    const bool ok = data && journal_io(tag, header, data, false) && publish(header, data, total);
    delete[] data;
    return ok;
}

bool AP_Mission_Storage::commit(const Item *items, uint16_t count, AP_Int16 &total)
{
    Journal header {count, 0, size_bytes(), 0, 0, 0};
    uint32_t entries = 0;
    for (uint16_t i = 1; i < count; i++) {
        entries += unsigned(items[i].altitude_bits != 0);
        if (items[i].precise) {
            if (!items[i].value.valid(items[i].record.id(), EXTENSION_VERSION)) {
                return false;
            }
            entries += items[i].value.required_blocks(items[i].record.id());
        }
    }
    if (entries > UINT16_MAX) {
        return false;
    }
    header.extensions = entries;
    if (FIRST_CMD + header.length() > header.size) {
        return false;
    }
    auto *data = NEW_NOTHROW uint8_t[MAX(1U, header.length())];
    if (!data) {
        return false;
    }
    uint32_t slot_count = 0;
    for (uint16_t i = 1; i < count; i++) {
        memcpy(data + (i - 1U) * sizeof(Record), &items[i].record, sizeof(Record));
        const uint8_t blocks = items[i].precise ? items[i].value.required_blocks(items[i].record.id()) : 0;
        const uint8_t slots = blocks + unsigned(items[i].altitude_bits != 0);
        for (uint8_t block = 0; block < slots; block++) {
            const uint32_t offset = header.length() - AP_Mission_Table::TRAILER_SIZE -
                                    (slot_count + 1U) * AP_Mission_Table::ENTRY_SIZE;
            const auto *params = reinterpret_cast<const uint8_t *>(&items[i].value);
            if (block == blocks) {
                AP_Mission_Table::pack_altitude(data + offset, i, items[i].record.bytes, params, blocks, items[i].altitude_bits);
            } else {
                AP_Mission_Table::pack_entry(data + offset, i, block, items[i].record.bytes, params);
            }
            slot_count++;
        }
    }
    if (header.back()) {
        // With no entries this clears any trailer an earlier mission left
        uint8_t *trailer = data + header.length() - AP_Mission_Table::TRAILER_SIZE;
        memset(trailer, 0, AP_Mission_Table::TRAILER_SIZE);
        if (header.extensions) {
            AP_Mission_Table::pack_trailer(trailer, header.extensions);
        }
    }
    // Keep the journal outside both generations, including both overlays.
    const uint32_t old_end = 4U + uint32_t(total.get()) * sizeof(Record);
    const uint32_t old_tail = table.reserved_bytes();
    const uint32_t slot = (MAX(old_end, FIRST_CMD + header.front()) + ALIGNMENT - 1) / ALIGNMENT;
    const uint32_t end = header.size - MAX(old_tail, header.back());
    const uint32_t cost = slot * ALIGNMENT + sizeof(header) + header.back();
    if (!on_sd && slot < IN_PLACE && cost <= end && cost + header.front() > end) {
        // Only spend time looking for a smaller delta when a full copy
        // would force an in-place update. Preserve whole record boundaries.
        const auto unchanged = [&](uint32_t offset) {
            Record record;
            return storage.read_block(&record, FIRST_CMD + offset, sizeof(record)) &&
                   memcmp(&record, data + offset, sizeof(record)) == 0;
        };
        while (header.changed() && unchanged(header.prefix)) {
            header.prefix += sizeof(Record);
        }
        while (header.changed() && unchanged(header.front() - header.suffix - sizeof(Record))) {
            header.suffix += sizeof(Record);
        }
    }
    header.crc = header.checksum(data);
    const bool fits = slot < IN_PLACE && cost + header.changed() <= end;
    const uint8_t tag = on_sd ? SD_FILE : (fits ? slot : IN_PLACE);
    uint32_t version;
    const bool ok = read_version(version) && committed(version) && sync() && hal.storage->sync() &&
                    (tag == IN_PLACE || journal_io(tag, header, data, true)) &&
                    set_version(version | (uint32_t(tag) << 16)) && sync() &&
                    (tag != IN_PLACE || save_count(total, 0)) &&
                    publish(header, data, total);
    delete[] data;
    return ok;
}
#endif // AP_MISSION_ENABLED && AP_MISSION_ATOMIC_UPLOAD
