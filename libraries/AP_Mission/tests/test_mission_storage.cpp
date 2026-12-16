#include <AP_gtest.h>
#include <AP_Mission/AP_Mission.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if AP_MISSION_ENABLED
using Record = AP_Mission_Storage::Record;
using Extension = AP_Mission_Storage::Extension;

// Flags, signed 24-bit altitude, then both coordinates. In particular
// the final two bytes of longitude must survive the 16-bit ID.
static constexpr uint8_t location[12] {
    0xC5, 0x11, 0x22, 0xFF, 0x19, 0x2A, 0x33, 0xEA, 0x14, 0x25, 0x36, 0x57
};

TEST(MissionStorage, LocationWithWideID)
{
    Record record {};
    uint8_t result[12] {};
    uint16_t param = 123;
    record.pack_location16(MAV_CMD_CONDITION_GATE, 0, location);
    EXPECT_EQ(record.id(), MAV_CMD_CONDITION_GATE);
    ASSERT_TRUE(record.unpack_location16(param, result, nullptr));
    EXPECT_EQ(param, 0);
    EXPECT_EQ(memcmp(location, result, sizeof(location)), 0);

    record.pack_location16(MAV_CMD_CONDITION_GATE, UINT16_MAX, location);
    EXPECT_FALSE(record.unpack_location16(param, result, nullptr));
    const Extension invalid {1.5f, 0, 0, 0};
    EXPECT_FALSE(record.unpack_location16(param, result, &invalid));
    const Extension extra {UINT16_MAX, 0, 0, 0};
    ASSERT_TRUE(record.unpack_location16(param, result, &extra));
    EXPECT_EQ(param, UINT16_MAX);
    EXPECT_EQ(memcmp(location, result, sizeof(location)), 0);
}

TEST(MissionStorage, LegacyRecords)
{
    Record record {};
    record.pack(MAV_CMD_NAV_WAYPOINT, 0xABCD, location);
    EXPECT_EQ(record.id(), MAV_CMD_NAV_WAYPOINT);
    EXPECT_EQ(record.p1(), 0xABCD);
    EXPECT_EQ(memcmp(record.bytes + 3, location, 12), 0);
    record.pack(MAV_CMD_NAV_SCRIPT_TIME, 0xDCBA, location);
    EXPECT_EQ(record.id(), MAV_CMD_NAV_SCRIPT_TIME);
    EXPECT_EQ(record.p1(), 0xDCBA);
    EXPECT_EQ(memcmp(record.bytes + 5, location, 10), 0);
}

TEST(MissionStorage, GateNotExecutable)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_CONDITION_GATE;
    item.frame = MAV_FRAME_GLOBAL;
    AP_Mission::Mission_Command cmd {};
    EXPECT_EQ(AP_Mission::mavlink_int_to_mission_cmd(item, cmd), MAV_MISSION_UNSUPPORTED);
}
#endif

AP_GTEST_MAIN()
