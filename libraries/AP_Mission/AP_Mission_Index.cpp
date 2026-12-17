/*
  Index of what a mission contains, so that callers do not scan every
  command. The index is built a few commands per index_update() and kept
  current by every write, truncate and replacement of the mission.
 */

#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED

#include "AP_Mission.h"

// commands counted by find_item(); the order matches Index::id_count
static const MAV_CMD tracked_ids[] = {
    MAV_CMD_NAV_LAND,
    MAV_CMD_NAV_VTOL_LAND,
    MAV_CMD_DO_LAND_START,
    MAV_CMD_NAV_TAKEOFF,
    MAV_CMD_NAV_VTOL_TAKEOFF,
    MAV_CMD_NAV_RETURN_TO_LAUNCH,
    MAV_CMD_DO_RETURN_PATH_START,
};
static_assert(ARRAY_SIZE(tracked_ids) == 7, "Index::id_count needs one entry per tracked command");

static bool is_land_leg_cmd(uint16_t id)
{
    return id == MAV_CMD_NAV_LAND || id == MAV_CMD_NAV_VTOL_LAND || id == MAV_CMD_NAV_PAYLOAD_PLACE;
}

void AP_Mission::index_reset()
{
    _index = {};
    _index.built_to = 1;
}

// record an index in a list kept in ascending order. false if it did not fit
bool AP_Mission::list_add(Index::List &list, uint16_t index)
{
    uint8_t pos = 0;
    while (pos < list.count && list.item[pos] < index) {
        pos++;
    }
    if (list.count == ARRAY_SIZE(list.item)) {
        list.overflow = true;
        if (pos == list.count) {
            return false;
        }
        // drop the highest to make room
        list.count--;
    }
    memmove(&list.item[pos + 1], &list.item[pos], (list.count - pos) * sizeof(list.item[0]));
    list.item[pos] = index;
    list.count++;
    return true;
}

// false if the removal cannot be tracked and the index must be rebuilt
bool AP_Mission::list_remove(Index::List &list, uint16_t index)
{
    for (uint8_t pos = 0; pos < list.count; pos++) {
        if (list.item[pos] == index) {
            memmove(&list.item[pos], &list.item[pos + 1], (list.count - pos - 1) * sizeof(list.item[0]));
            list.count--;
            return !list.overflow;
        }
    }
    // not listed: fine unless it may have been dropped for lack of room
    return !list.overflow;
}

void AP_Mission::index_add(uint16_t index, const Mission_Command &cmd)
{
    for (uint8_t i = 0; i < ARRAY_SIZE(tracked_ids); i++) {
        if (cmd.id == tracked_ids[i]) {
            _index.id_count[i]++;
        }
    }
    if (is_takeoff_type_cmd(cmd.id) && cmd.content.location.alt == 0) {
        _index.zero_alt_takeoff++;
    }
    if (stored_in_location(cmd.id) && cmd.content.location.terrain_alt) {
        _index.terrain_alt++;
    }
    if (cmd.id == MAV_CMD_DO_LAND_START) {
        list_add(_index.land_start, index);
    } else if (cmd.id == MAV_CMD_DO_RETURN_PATH_START) {
        list_add(_index.return_path, index);
    } else if (is_land_leg_cmd(cmd.id)) {
        list_add(_index.land, index);
    }
}

// false if the index must be rebuilt
bool AP_Mission::index_remove(uint16_t index, const Mission_Command &cmd)
{
    bool ok = true;
    for (uint8_t i = 0; i < ARRAY_SIZE(tracked_ids); i++) {
        if (cmd.id == tracked_ids[i]) {
            if (_index.id_count[i] == 0) {
                ok = false;
            } else {
                _index.id_count[i]--;
            }
        }
    }
    if (is_takeoff_type_cmd(cmd.id) && cmd.content.location.alt == 0) {
        if (_index.zero_alt_takeoff == 0) {
            ok = false;
        } else {
            _index.zero_alt_takeoff--;
        }
    }
    if (stored_in_location(cmd.id) && cmd.content.location.terrain_alt) {
        if (_index.terrain_alt == 0) {
            ok = false;
        } else {
            _index.terrain_alt--;
        }
    }
    if (cmd.id == MAV_CMD_DO_LAND_START) {
        ok = list_remove(_index.land_start, index) && ok;
    } else if (cmd.id == MAV_CMD_DO_RETURN_PATH_START) {
        ok = list_remove(_index.return_path, index) && ok;
    } else if (is_land_leg_cmd(cmd.id)) {
        ok = list_remove(_index.land, index) && ok;
    }
    return ok;
}

// index the next few commands
void AP_Mission::index_update()
{
    WITH_SEMAPHORE(_rsem);
    if (_index.built_to == 0) {
        index_reset();
    }
    for (uint16_t n = 0; n < AP_MISSION_INDEX_STEP_ITEMS && !index_complete(); n++) {
        Mission_Command cmd;
        if (read_cmd_from_storage(_index.built_to, cmd)) {
            index_add(_index.built_to, cmd);
        }
        _index.built_to++;
    }
}

AP_Mission::ScanResult AP_Mission::find_item(MAV_CMD command) const
{
    for (uint8_t i = 0; i < ARRAY_SIZE(tracked_ids); i++) {
        if (command == tracked_ids[i]) {
            if (_index.id_count[i] > 0) {
                return ScanResult::FOUND;
            }
            return index_complete() ? ScanResult::NOT_FOUND : ScanResult::PENDING;
        }
    }
    // the index does not follow this command
    return ScanResult::PENDING;
}

AP_Mission::ScanResult AP_Mission::find_zero_alt_takeoff() const
{
    if (_index.zero_alt_takeoff > 0) {
        return ScanResult::FOUND;
    }
    return index_complete() ? ScanResult::NOT_FOUND : ScanResult::PENDING;
}

AP_Mission::ScanResult AP_Mission::shortest_land_leg_m(float &leg_m) const
{
    if (!index_complete()) {
        return ScanResult::PENDING;
    }
    bool found = false;
    for (uint8_t n = 0; n < _index.land.count; n++) {
        const uint16_t i = _index.land.item[n];
        Mission_Command land, prev;
        if (i < 2 || !read_cmd_from_storage(i, land) || !read_cmd_from_storage(i - 1, prev) ||
            prev.id != MAV_CMD_NAV_WAYPOINT) {
            continue;
        }
        const float dist = land.content.location.get_distance(prev.content.location);
        if (!found || dist < leg_m) {
            leg_m = dist;
            found = true;
        }
    }
    return found ? ScanResult::FOUND : ScanResult::NOT_FOUND;
}

#endif  // AP_MISSION_ENABLED
