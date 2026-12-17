#include "AP_Mission_Tail.h"

#if AP_MISSION_ENABLED

#include <AP_Math/crc.h>
#include <string.h>

#define TAIL_MAGIC 0x314C544DU  // "MTL1"
#define TAIL_VERSION 1

void AP_Mission_Tail::load(uint32_t records_end)
{
    _used = 0;
    if (_backend.size() < TRAILER_SIZE) {
        return;
    }
    uint8_t t[TRAILER_SIZE];
    if (!_backend.read(area_end(), t, sizeof(t))) {
        return;
    }
    uint32_t magic;
    uint16_t used;
    memcpy(&magic, &t[0], 4);
    memcpy(&used, &t[4], 2);
    if (magic != TAIL_MAGIC || t[6] != TAIL_VERSION || t[7] != crc_crc8(t, 7)) {
        return;
    }
    if (used > area_end() || records_end > area_end() - used) {
        return;
    }
    _used = used;
}

uint8_t AP_Mission_Tail::entry_crc(uint8_t type, uint8_t len, const uint8_t *payload)
{
    uint8_t buf[2 + MAX_PAYLOAD];
    buf[0] = type;
    buf[1] = len;
    memcpy(&buf[2], payload, len);
    return crc_crc8(buf, 2 + len);
}

bool AP_Mission_Tail::write_trailer(uint16_t used)
{
    uint8_t t[TRAILER_SIZE];
    const uint32_t magic = TAIL_MAGIC;
    memcpy(&t[0], &magic, 4);
    memcpy(&t[4], &used, 2);
    t[6] = TAIL_VERSION;
    t[7] = crc_crc8(t, 7);
    return _backend.write(area_end(), t, sizeof(t));
}

AP_Mission_Tail::Status AP_Mission_Tail::read_entry(uint16_t pos, Entry &e) const
{
    if (pos >= _used || uint32_t(_used - pos) < ENTRY_OVERHEAD) {
        return Status::CORRUPT;
    }
    const uint32_t top = area_end() - pos;
    uint8_t lt[2];
    if (!_backend.read(top - 2, lt, sizeof(lt))) {
        return Status::IO_ERROR;
    }
    e.pos = pos;
    e.len = lt[0];
    e.type = lt[1];
    const uint32_t total = uint32_t(e.len) + ENTRY_OVERHEAD;
    if (total > uint32_t(_used - pos)) {
        return Status::CORRUPT;
    }
    e.crc_ok = false;
    if (e.len <= MAX_PAYLOAD) {
        uint8_t crc;
        if (!_backend.read(top - total, e.payload, e.len) ||
            !_backend.read(top - total + e.len, &crc, 1)) {
            return Status::IO_ERROR;
        }
        e.crc_ok = (crc == entry_crc(e.type, e.len, e.payload));
    }
    return Status::OK;
}

bool AP_Mission_Tail::append(Type type, const uint8_t *payload, uint8_t len, uint32_t records_end)
{
    if (len > MAX_PAYLOAD) {
        return false;
    }
    const uint32_t total = uint32_t(len) + ENTRY_OVERHEAD;
    if (_used + total > 0xFFFF || records_end > area_end() - _used || area_end() - _used - records_end < total) {
        return false;
    }
    uint8_t buf[MAX_PAYLOAD + ENTRY_OVERHEAD];
    memcpy(buf, payload, len);
    buf[len] = entry_crc(uint8_t(type), len, payload);
    buf[len+1] = len;
    buf[len+2] = uint8_t(type);
    // the entry is complete before the trailer counts it
    if (!_backend.write(area_end() - _used - total, buf, total) ||
        !write_trailer(_used + total)) {
        return false;
    }
    _used += total;
    return true;
}

bool AP_Mission_Tail::write_payload(const Entry &e, const uint8_t *payload)
{
    const uint32_t total = uint32_t(e.len) + ENTRY_OVERHEAD;
    const uint32_t low = area_end() - e.pos - total;
    const uint8_t crc = entry_crc(e.type, e.len, payload);
    return _backend.write(low, payload, e.len) &&
           _backend.write(low + e.len, &crc, 1);
}

bool AP_Mission_Tail::free_entry(const Entry &e)
{
    const uint32_t total = uint32_t(e.len) + ENTRY_OVERHEAD;
    const uint32_t low = area_end() - e.pos - total;
    const uint8_t type = uint8_t(Type::FREE);
    const uint8_t crc = entry_crc(type, e.len, e.payload);
    // crc first: an entry torn between the two writes fails its CRC
    return _backend.write(low + e.len, &crc, 1) &&
           _backend.write(low + e.len + 2, &type, 1);
}

void AP_Mission_Tail::trim()
{
    const uint16_t old_used = _used;
    for (;;) {
        Entry last;
        bool have = false;
        const Status status = walk([&](const Entry &e) {
            last = e;
            have = true;
        });
        if (status != Status::OK || !have || !last.crc_ok || last.type != uint8_t(Type::FREE)) {
            break;
        }
        _used = last.pos;
    }
    if (_used != old_used && !write_trailer(_used)) {
        _used = old_used;
    }
}

bool AP_Mission_Tail::find_supplement(uint16_t index, uint16_t record_crc, uint8_t *data, uint8_t &len) const
{
    bool found = false;
    uint16_t crc = 0;
    walk([&](const Entry &e) {
        // the newest entry for the item decides
        if (is_supplement(e) && supplement_index(e) == index) {
            found = true;
            crc = supplement_crc(e);
            len = e.len - SUPPLEMENT_HEADER;
            memcpy(data, &e.payload[SUPPLEMENT_HEADER], len);
        }
    });
    return found && crc == record_crc;
}

bool AP_Mission_Tail::set_supplement(uint16_t index, uint16_t record_crc, const uint8_t *data, uint8_t len, uint32_t records_end)
{
    if (len > MAX_SUPPLEMENT_DATA) {
        return false;
    }
    uint8_t payload[MAX_PAYLOAD];
    memcpy(&payload[0], &index, 2);
    memcpy(&payload[2], &record_crc, 2);
    memcpy(&payload[SUPPLEMENT_HEADER], data, len);
    const uint8_t plen = SUPPLEMENT_HEADER + len;

    // entries below one which can't be followed would never be found;
    // a failed read says nothing about the entries, so leave them alone
    switch (walk([](const Entry &) {})) {
    case Status::OK:
        break;
    case Status::CORRUPT:
        clear();
        if (_used != 0) {
            return false;
        }
        break;
    case Status::IO_ERROR:
        return false;
    }

    // the entry the item has now, if any
    Entry old;
    bool have_old = false;
    if (walk([&](const Entry &e) {
            if (is_supplement(e) && supplement_index(e) == index) {
                old = e;
                have_old = true;
            }
        }) != Status::OK) {
        return false;
    }

    if (have_old && old.len == plen) {
        return write_payload(old, payload);
    }
    // the new entry is in place before the old one goes
    if (!append(Type::SUPPLEMENT, payload, plen, records_end)) {
        return false;
    }
    if (have_old) {
        free_entry(old);
        trim();
    }
    return true;
}

void AP_Mission_Tail::drop_supplement(uint16_t index)
{
    if (_used == 0) {
        return;
    }
    walk([&](const Entry &e) {
        if (is_supplement(e) && supplement_index(e) == index) {
            free_entry(e);
        }
    });
    trim();
}

void AP_Mission_Tail::drop_from(uint16_t index)
{
    if (_used == 0) {
        return;
    }
    walk([&](const Entry &e) {
        if (is_supplement(e) && supplement_index(e) >= index) {
            free_entry(e);
        }
    });
    trim();
}

void AP_Mission_Tail::clear()
{
    if (_used != 0 && write_trailer(0)) {
        _used = 0;
    }
}

#endif  // AP_MISSION_ENABLED
