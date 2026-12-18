#include "AP_Mission_Stage.h"

#if AP_MISSION_ENABLED && AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD

#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <string.h>

using Table = AP_Mission_Table;

bool AP_Mission_Stage::begin()
{
    const uint8_t blank[HEADER_SIZE] {};
    _next = 1;
    _entries = 0;
    _record_crc = 0;
    _slot_crc = 0;
    _record_len = 0;
    _slot_len = 0;
    _failed = false;
    _open = _io.write(_area, blank, sizeof(blank)) && _io.sync();
    return _open;
}

uint16_t AP_Mission_Stage::header_crc(const Header &h)
{
    return crc16_ccitt(reinterpret_cast<const uint8_t *>(&h), offsetof(Header, crc), 0xFFFF);
}

bool AP_Mission_Stage::flush_records()
{
    if (_record_len == 0) {
        return true;
    }
    // the buffer ends at the item after the last one added
    const uint32_t end = record_offset(_next);
    const bool ok = _io.write(end - _record_len, _records, _record_len);
    _record_len = 0;
    return ok;
}

bool AP_Mission_Stage::flush_slots()
{
    if (_slot_len == 0) {
        return true;
    }
    // slots _entries - _slot_len .. _entries - 1 are in the buffer
    const uint32_t bytes = uint32_t(_slot_len) * Table::ENTRY_SIZE;
    const uint32_t address = slot_offset(_area, _entries - 1);
    const bool ok = _io.write(address, _slots + sizeof(_slots) - bytes, bytes);
    _slot_len = 0;
    return ok;
}

bool AP_Mission_Stage::add(uint16_t index, const uint8_t *record, const uint8_t *params, uint8_t blocks, uint32_t altitude_bits)
{
    if (!_open || _failed || index != _next || index > Table::MAX_ITEM || blocks > Table::MAX_BLOCKS) {
        return false;
    }
    const uint32_t slots = blocks + unsigned(altitude_bits != 0);
    const uint32_t entries = _entries + slots;
    // both fronts are checked before anything is written
    if (entries > UINT16_MAX || record_offset(index + 1U) + reserved(entries) > _area) {
        return false;
    }
    if (uint32_t(_record_len) + Table::RECORD_BYTES > BUFFER_SIZE && !flush_records()) {
        _failed = true;
        return false;
    }
    memcpy(_records + _record_len, record, Table::RECORD_BYTES);
    _record_len += Table::RECORD_BYTES;
    _record_crc = crc_crc32(_record_crc, record, Table::RECORD_BYTES);

    for (uint8_t block = 0; block < slots; block++) {
        if (_slot_len == ENTRIES_PER_BUFFER && !flush_slots()) {
            _failed = true;
            return false;
        }
        uint8_t entry[Table::ENTRY_SIZE];
        if (block == blocks) {
            Table::pack_altitude(entry, index, record, params, blocks, altitude_bits);
        } else {
            Table::pack_entry(entry, index, block, record, params);
        }
        _slot_len++;
        _entries++;
        memcpy(_slots + sizeof(_slots) - _slot_len * Table::ENTRY_SIZE, entry, sizeof(entry));
        _slot_crc = crc_crc32(_slot_crc, entry, sizeof(entry));
    }
    _next++;
    return true;
}

void AP_Mission_Stage::summarise(Summary &s, uint32_t area_size, uint16_t count, uint16_t extensions, uint16_t flags,
                                 uint32_t record_crc, uint32_t slot_crc, const uint8_t *trailer)
{
    s.area_size = area_size;
    s.count = count;
    s.extensions = extensions;
    s.flags = flags;
    s.record_crc = record_crc;
    s.slot_crc = slot_crc;
    memcpy(s.trailer, trailer, sizeof(s.trailer));
}

bool AP_Mission_Stage::finish(uint16_t count, uint16_t flags)
{
    // flushing records in the wrong place would hide a missing item
    if (!_open || _failed || count == 0 || _next != count || (flags & ~FLAGS_KNOWN) != 0) {
        return false;
    }
    uint8_t trailer[Table::TRAILER_SIZE] {};
    if (_entries != 0) {
        Table::pack_trailer(trailer, _entries);
    }
    _open = false;
    if (!flush_records() || !flush_slots()) {
        return false;
    }
    // with no extensions the area end is cleared only if records leave room
    if (has_trailer(_area, count, _entries) && !_io.write(_area - Table::TRAILER_SIZE, trailer, sizeof(trailer))) {
        return false;
    }
    if (!has_trailer(_area, count, _entries)) {
        memset(trailer, 0, sizeof(trailer));
    }
    Summary s;
    summarise(s, _area, count, _entries, flags, _record_crc, _slot_crc, trailer);
    Header h {};
    h.magic = MAGIC;
    h.format = FORMAT;
    h.flags = flags;
    h.area_size = _area;
    h.count = count;
    h.extensions = _entries;
    h.image_crc = crc_crc32(0, reinterpret_cast<const uint8_t *>(&s), sizeof(s));
    h.crc = header_crc(h);
    if (!_io.sync() || !_io.write(_area, &h, sizeof(h)) || !_io.sync()) {
        return false;
    }
    // read back what the card holds before anything depends on it
    Info info;
    return check(_io, _area, info) == Status::VALID && info.count == count && info.extensions == _entries;
}

// Read the image in the order the writer's CRCs were taken.
bool AP_Mission_Stage::read_image(AP_Mission_PageIO &io, uint32_t area_size, uint16_t count, uint16_t extensions,
                                  uint16_t flags, uint32_t &image_crc)
{
    uint8_t buffer[BUFFER_SIZE];
    uint32_t record_crc = 0;
    uint32_t slot_crc = 0;
    const uint32_t record_bytes = uint32_t(count - 1U) * Table::RECORD_BYTES;
    for (uint32_t done = 0; done < record_bytes;) {
        const uint32_t n = MIN(record_bytes - done, BUFFER_SIZE);
        if (!io.read(record_offset(1) + done, buffer, n)) {
            return false;
        }
        record_crc = crc_crc32(record_crc, buffer, n);
        done += n;
    }
    for (uint32_t slot = 0; slot < extensions;) {
        const uint32_t n = MIN(uint32_t(extensions) - slot, ENTRIES_PER_BUFFER);
        // slots slot .. slot + n - 1, the highest slot at the lowest address
        if (!io.read(slot_offset(area_size, slot + n - 1), buffer, n * Table::ENTRY_SIZE)) {
            return false;
        }
        for (uint32_t i = n; i > 0; i--) {
            slot_crc = crc_crc32(slot_crc, buffer + (i - 1) * Table::ENTRY_SIZE, Table::ENTRY_SIZE);
        }
        slot += n;
    }
    uint8_t trailer[Table::TRAILER_SIZE] {};
    if (has_trailer(area_size, count, extensions) && !io.read(area_size - Table::TRAILER_SIZE, trailer, sizeof(trailer))) {
        return false;
    }
    Summary s;
    summarise(s, area_size, count, extensions, flags, record_crc, slot_crc, trailer);
    image_crc = crc_crc32(0, reinterpret_cast<const uint8_t *>(&s), sizeof(s));
    return true;
}

AP_Mission_Stage::Status AP_Mission_Stage::check(AP_Mission_PageIO &io, uint32_t area_size, Info &info)
{
    Header h;
    if (!io.read(area_size, &h, sizeof(h))) {
        return Status::IO_ERROR;
    }
    if (h.magic != MAGIC) {
        return Status::NONE;
    }
    if (h.crc != header_crc(h) || h.format != FORMAT || h.area_size != area_size || (h.flags & ~FLAGS_KNOWN) != 0 ||
        h.count == 0 || uint32_t(h.count) > Table::MAX_ITEM + 1U ||
        record_offset(h.count) + reserved(h.extensions) > area_size) {
        return Status::INVALID;
    }
    uint32_t image_crc;
    if (!read_image(io, area_size, h.count, h.extensions, h.flags, image_crc)) {
        return Status::IO_ERROR;
    }
    if (image_crc != h.image_crc) {
        return Status::INVALID;
    }
    info.count = h.count;
    info.extensions = h.extensions;
    info.flags = h.flags;
    return Status::VALID;
}

#endif  // AP_MISSION_ENABLED && AP_MISSION_PAGED_STORAGE && AP_MISSION_ATOMIC_UPLOAD
