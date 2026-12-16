#include "AP_Mission_config.h"

#if AP_MISSION_ENABLED
#include "AP_Mission.h"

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

bool AP_Mission_Storage::read(uint32_t index, Record &record) const
{
    return index < capacity() && storage.read_block(&record, 4U + index * sizeof(record), sizeof(record));
}

bool AP_Mission_Storage::write(uint32_t index, const Record &record)
{
    return index < capacity() && storage.write_block(4U + index * sizeof(record), &record, sizeof(record));
}

#endif // AP_MISSION_ENABLED
