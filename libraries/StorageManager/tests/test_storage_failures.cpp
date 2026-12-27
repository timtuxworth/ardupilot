/*
  Check that one SD storage file cannot clear another file's failure.
 */
#include <AP_gtest.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_SDCARD_STORAGE_ENABLED
#include <AP_HAL_SITL/Scheduler.h>
#include <errno.h>
#include <unistd.h>

// Simulate the result of the next sync in this test process.
static bool fail_sync;
static unsigned sync_count;
extern "C" int fsync(int fd)
{
    sync_count++;
    if (fail_sync) {
        fail_sync = false;
        errno = EIO;
        return -1;
    }
    return 0;
}

static void flush_after_ms(uint32_t delay_ms)
{
    hal.scheduler->stop_clock(AP_HAL::micros64() + delay_ms * 1000ULL);
    HALSITL::Scheduler::timer_event();
}

TEST(StorageFailures, IndependentRecovery)
{
    static StorageAccess mission(StorageManager::StorageMission);
    static StorageAccess fence(StorageManager::StorageFence);
    static bool attached;
    if (!attached) {
        ASSERT_TRUE(mission.attach_file("test_mission.stg", 4));
        ASSERT_TRUE(fence.attach_file("test_fence.stg", 4));
        unlink("test_mission.stg");
        unlink("test_fence.stg");
        attached = true;
    }

    sync_count = 0;
    mission.write_byte(0, 1);
    fail_sync = true;
    flush_after_ms(2000);
    ASSERT_EQ(sync_count, 1U);
    ASSERT_TRUE(StorageManager::storage_failed());

    fence.write_byte(0, 2);
    flush_after_ms(100);
    EXPECT_EQ(sync_count, 2U);
    EXPECT_TRUE(StorageManager::storage_failed());

    // A successful fence sync must not shorten the mission retry delay.
    mission.write_byte(0, 3);
    flush_after_ms(1000);
    EXPECT_EQ(sync_count, 2U);
    EXPECT_TRUE(StorageManager::storage_failed());
    flush_after_ms(900);
    EXPECT_EQ(sync_count, 3U);
    EXPECT_FALSE(StorageManager::storage_failed());
}
#endif

AP_GTEST_MAIN()
