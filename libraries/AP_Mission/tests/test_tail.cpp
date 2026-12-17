#include <AP_gtest.h>

#include <AP_Mission/AP_Mission_Tail.h>
#include <AP_Math/crc.h>

#include <map>
#include <memory>
#include <random>
#include <string.h>
#include <vector>

namespace {

class MemBackend : public AP_Mission_Backend {
public:
    explicit MemBackend(uint32_t size) : bytes(size, 0xFF) {}
    uint32_t size() const override { return bytes.size(); }
    bool read(uint32_t offset, void *dst, size_t n) const override {
        if (offset + n > bytes.size()) { return false; }
        memcpy(dst, &bytes[offset], n);
        return true;
    }
    bool write(uint32_t offset, const void *src, size_t n) override {
        if (offset + n > bytes.size()) { return false; }
        memcpy(&bytes[offset], src, n);
        return true;
    }
    std::vector<uint8_t> bytes;
};

// fails the n'th read, or the n'th write, counting from when armed
class FailingBackend : public MemBackend {
public:
    using MemBackend::MemBackend;
    bool read(uint32_t offset, void *dst, size_t n) const override {
        if (fail_read && reads++ == fail_read - 1) {
            return false;
        }
        return MemBackend::read(offset, dst, n);
    }
    bool write(uint32_t offset, const void *src, size_t n) override {
        if (fail_write && writes++ == fail_write - 1) {
            return false;
        }
        return MemBackend::write(offset, src, n);
    }
    void arm(uint32_t read_n, uint32_t write_n) {
        fail_read = read_n;
        fail_write = write_n;
        reads = 0;
        writes = 0;
    }
    uint32_t fail_read = 0;
    uint32_t fail_write = 0;
    mutable uint32_t reads = 0;
    uint32_t writes = 0;
};

constexpr uint32_t SIZE = 400;
constexpr uint32_t TRAILER = AP_Mission_Tail::TRAILER_SIZE;
constexpr uint32_t OVERHEAD = AP_Mission_Tail::ENTRY_OVERHEAD;
constexpr uint32_t SUPP = AP_Mission_Tail::SUPPLEMENT_HEADER;

// find a supplement and compare its data
::testing::AssertionResult has(const AP_Mission_Tail &t, uint16_t index, uint16_t crc, const std::vector<uint8_t> &want)
{
    uint8_t data[AP_Mission_Tail::MAX_SUPPLEMENT_DATA];
    uint8_t len = 0;
    if (!t.find_supplement(index, crc, data, len)) {
        return ::testing::AssertionFailure() << "item " << index << " not found";
    }
    if (std::vector<uint8_t>(data, data+len) != want) {
        return ::testing::AssertionFailure() << "item " << index << " has other data";
    }
    return ::testing::AssertionSuccess();
}

}

// storage which never held an entry has nothing reserved and nothing written
TEST(MissionTail, EmptyCostsNothing)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    EXPECT_TRUE(tail.empty());
    EXPECT_EQ(0u, tail.reserved_bytes());
    tail.drop_supplement(3);
    tail.drop_from(0);
    tail.clear();
    for (auto b : mem.bytes) {
        EXPECT_EQ(0xFF, b);
    }
}

TEST(MissionTail, SetFindAndReload)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    const uint8_t b[] {9, 8, 7, 6, 5};
    ASSERT_TRUE(tail.set_supplement(4, 0x1111, a, sizeof(a), 100));
    ASSERT_TRUE(tail.set_supplement(7, 0x2222, b, sizeof(b), 100));
    EXPECT_EQ(TRAILER + (SUPP+2+OVERHEAD) + (SUPP+5+OVERHEAD), tail.reserved_bytes());
    EXPECT_TRUE(has(tail, 4, 0x1111, {1, 2}));
    EXPECT_TRUE(has(tail, 7, 0x2222, {9, 8, 7, 6, 5}));
    EXPECT_FALSE(has(tail, 5, 0x1111, {}));

    AP_Mission_Tail again(mem);
    again.load(100);
    EXPECT_EQ(tail.reserved_bytes(), again.reserved_bytes());
    EXPECT_TRUE(has(again, 4, 0x1111, {1, 2}));
    EXPECT_TRUE(has(again, 7, 0x2222, {9, 8, 7, 6, 5}));
}

// a supplement written for one record is not applied to another
TEST(MissionTail, StaleRecordCrc)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    ASSERT_TRUE(tail.set_supplement(4, 0x1111, a, sizeof(a), 100));
    ASSERT_TRUE(tail.set_supplement(5, 0x3333, a, sizeof(a), 100));
    EXPECT_FALSE(has(tail, 4, 0x1112, {1, 2}));
    // only the item whose record changed is affected
    EXPECT_TRUE(has(tail, 5, 0x3333, {1, 2}));
}

TEST(MissionTail, ReplaceSameLengthInPlace)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2}, b[] {3, 4};
    ASSERT_TRUE(tail.set_supplement(4, 0x1111, a, sizeof(a), 100));
    const uint32_t used = tail.reserved_bytes();
    ASSERT_TRUE(tail.set_supplement(4, 0x2222, b, sizeof(b), 100));
    EXPECT_EQ(used, tail.reserved_bytes());
    EXPECT_TRUE(has(tail, 4, 0x2222, {3, 4}));
    EXPECT_FALSE(has(tail, 4, 0x1111, {1, 2}));
}

TEST(MissionTail, ReplaceDifferentLength)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2}, b[] {3, 4, 5}, c[] {6};
    ASSERT_TRUE(tail.set_supplement(4, 0x1111, a, sizeof(a), 100));
    ASSERT_TRUE(tail.set_supplement(5, 0x1111, a, sizeof(a), 100));
    // the old entry is not the newest, so its space is kept as a free entry
    ASSERT_TRUE(tail.set_supplement(4, 0x2222, b, sizeof(b), 100));
    EXPECT_TRUE(has(tail, 4, 0x2222, {3, 4, 5}));
    EXPECT_TRUE(has(tail, 5, 0x1111, {1, 2}));
    // the replacement goes on the newest end first, so the entry it
    // replaces is left as a free entry under it
    const uint32_t before = tail.reserved_bytes();
    ASSERT_TRUE(tail.set_supplement(4, 0x3333, c, sizeof(c), 100));
    EXPECT_TRUE(has(tail, 4, 0x3333, {6}));
    EXPECT_EQ(before + SUPP + 1 + OVERHEAD, tail.reserved_bytes());
    // dropping it frees the newest entry and the free one under it, but
    // not the item 5 entry below that, nor the free entry under item 5
    tail.drop_supplement(4);
    const uint32_t entry = SUPP + 2 + OVERHEAD;
    EXPECT_EQ(TRAILER + 2*entry, tail.reserved_bytes());
    EXPECT_TRUE(has(tail, 5, 0x1111, {1, 2}));
}

TEST(MissionTail, DropGivesSpaceBack)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    for (uint16_t i = 1; i <= 4; i++) {
        ASSERT_TRUE(tail.set_supplement(i, 0x1111, a, sizeof(a), 100));
    }
    const uint32_t entry = SUPP + 2 + OVERHEAD;
    tail.drop_supplement(2);
    EXPECT_FALSE(has(tail, 2, 0x1111, {1, 2}));
    // not at the end, so it stays as a free entry
    EXPECT_EQ(TRAILER + 4*entry, tail.reserved_bytes());
    tail.drop_supplement(4);
    // 4 was the newest and 2 is free but under 3: only 4 goes
    EXPECT_EQ(TRAILER + 3*entry, tail.reserved_bytes());
    tail.drop_supplement(3);
    // now 2 is at the end and goes too
    EXPECT_EQ(TRAILER + entry, tail.reserved_bytes());
    tail.drop_supplement(1);
    EXPECT_TRUE(tail.empty());

    AP_Mission_Tail again(mem);
    again.load(100);
    EXPECT_TRUE(again.empty());
}

TEST(MissionTail, DropFrom)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    for (uint16_t i : {5, 2, 9, 3}) {
        ASSERT_TRUE(tail.set_supplement(i, 0x1111, a, sizeof(a), 100));
    }
    tail.drop_from(4);
    EXPECT_TRUE(has(tail, 2, 0x1111, {1, 2}));
    EXPECT_TRUE(has(tail, 3, 0x1111, {1, 2}));
    EXPECT_FALSE(has(tail, 5, 0x1111, {1, 2}));
    EXPECT_FALSE(has(tail, 9, 0x1111, {1, 2}));
    tail.drop_from(0);
    EXPECT_TRUE(tail.empty());
}

TEST(MissionTail, NoSpace)
{
    MemBackend mem(100);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    const uint32_t entry = SUPP + 2 + OVERHEAD;   // 9
    // records end at 100 - 8 - 2*9 = 74: room for two entries
    ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 74));
    ASSERT_TRUE(tail.set_supplement(2, 1, a, sizeof(a), 74));
    EXPECT_FALSE(tail.set_supplement(3, 1, a, sizeof(a), 74));
    EXPECT_EQ(TRAILER + 2*entry, tail.reserved_bytes());
    EXPECT_TRUE(has(tail, 1, 1, {1, 2}));
    // records already running into the trailer get nothing
    MemBackend mem2(100);
    AP_Mission_Tail t2(mem2);
    t2.load(0);
    EXPECT_FALSE(t2.set_supplement(1, 1, a, sizeof(a), 95));
    EXPECT_TRUE(t2.empty());
}

// a trailer claiming room records are using is ignored
TEST(MissionTail, TrailerOverlappingRecords)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
    AP_Mission_Tail again(mem);
    again.load(SIZE - 10);
    EXPECT_TRUE(again.empty());
}

// older firmware writing records over the container is noticed
TEST(MissionTail, OverwrittenByOlderFirmware)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
    ASSERT_TRUE(tail.set_supplement(2, 1, a, sizeof(a), 100));
    const uint32_t entry = SUPP + 2 + OVERHEAD;
    const uint32_t end = SIZE - TRAILER;

    // over the payload of the second entry
    memset(&mem.bytes[end - 2*entry], 0x11, 3);
    AP_Mission_Tail t2(mem);
    t2.load(100);
    EXPECT_TRUE(has(t2, 1, 1, {1, 2}));
    EXPECT_FALSE(has(t2, 2, 1, {1, 2}));

    // over the trailer
    memset(&mem.bytes[end], 0x11, TRAILER);
    AP_Mission_Tail t3(mem);
    t3.load(100);
    EXPECT_TRUE(t3.empty());
}

// an entry whose length can't be followed hides those below it, and
// the next write starts the container afresh
TEST(MissionTail, BrokenStackIsReset)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
    ASSERT_TRUE(tail.set_supplement(2, 1, a, sizeof(a), 100));
    // length byte of the first entry
    mem.bytes[SIZE - TRAILER - 2] = 200;
    AP_Mission_Tail t2(mem);
    t2.load(100);
    EXPECT_FALSE(has(t2, 1, 1, {1, 2}));
    EXPECT_FALSE(has(t2, 2, 1, {1, 2}));
    ASSERT_TRUE(t2.set_supplement(3, 1, a, sizeof(a), 100));
    EXPECT_TRUE(has(t2, 3, 1, {1, 2}));
    EXPECT_EQ(TRAILER + SUPP + 2 + OVERHEAD, t2.reserved_bytes());
}

// a read which fails while setting a supplement must not cost the others
TEST(MissionTail, ReadErrorKeepsOtherSupplements)
{
    const uint8_t a[] {1, 2};
    const uint8_t b[] {3, 4, 5};
    bool failed_any = false;
    for (uint32_t n = 1; n < 40; n++) {
        FailingBackend mem(SIZE);
        AP_Mission_Tail tail(mem);
        tail.load(0);
        ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
        ASSERT_TRUE(tail.set_supplement(2, 1, a, sizeof(a), 100));
        mem.arm(n, 0);
        const bool ok = tail.set_supplement(3, 1, b, sizeof(b), 100);
        mem.arm(0, 0);
        if (!ok) {
            failed_any = true;
        }
        EXPECT_TRUE(has(tail, 1, 1, {1, 2})) << "read " << n;
        EXPECT_TRUE(has(tail, 2, 1, {1, 2})) << "read " << n;
        // and what was durable is still there after a reload
        AP_Mission_Tail t2(mem);
        t2.load(100);
        EXPECT_TRUE(has(t2, 1, 1, {1, 2})) << "read " << n;
        EXPECT_TRUE(has(t2, 2, 1, {1, 2})) << "read " << n;
        // the retry succeeds
        ASSERT_TRUE(tail.set_supplement(3, 1, b, sizeof(b), 100)) << "read " << n;
        EXPECT_TRUE(has(tail, 3, 1, {3, 4, 5})) << "read " << n;
        EXPECT_TRUE(has(tail, 1, 1, {1, 2})) << "read " << n;
    }
    EXPECT_TRUE(failed_any);
}

// a write which fails while replacing or adding leaves the others readable
TEST(MissionTail, WriteErrorKeepsOtherSupplements)
{
    const uint8_t a[] {1, 2};
    const uint8_t b[] {3, 4, 5};
    bool failed_any = false;
    for (uint32_t n = 1; n < 12; n++) {
        FailingBackend mem(SIZE);
        AP_Mission_Tail tail(mem);
        tail.load(0);
        ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
        ASSERT_TRUE(tail.set_supplement(2, 1, a, sizeof(a), 100));
        mem.arm(0, n);
        // a different length so the old entry is replaced, not rewritten
        const bool ok = tail.set_supplement(1, 1, b, sizeof(b), 100);
        mem.arm(0, 0);
        if (!ok) {
            failed_any = true;
        }
        EXPECT_TRUE(has(tail, 2, 1, {1, 2})) << "write " << n;
        AP_Mission_Tail t2(mem);
        t2.load(100);
        EXPECT_TRUE(has(t2, 2, 1, {1, 2})) << "write " << n;
        EXPECT_TRUE(ok ? has(t2, 1, 1, {3, 4, 5}) : has(t2, 1, 1, {1, 2})) << "write " << n;
        ASSERT_TRUE(tail.set_supplement(1, 1, b, sizeof(b), 100)) << "write " << n;
        EXPECT_TRUE(has(tail, 1, 1, {3, 4, 5})) << "write " << n;
        EXPECT_TRUE(has(tail, 2, 1, {1, 2})) << "write " << n;
    }
    EXPECT_TRUE(failed_any);
}

// entries of a type we don't know are skipped by their length
TEST(MissionTail, UnknownTypeSkipped)
{
    MemBackend mem(SIZE);
    // an entry of type 9 with 3 payload bytes, then the trailer
    const uint32_t end = SIZE - TRAILER;
    uint8_t buf[3 + OVERHEAD] {0xAA, 0xBB, 0xCC};
    uint8_t chk[2 + 3] {9, 3, 0xAA, 0xBB, 0xCC};
    buf[3] = crc_crc8(chk, sizeof(chk));
    buf[4] = 3;
    buf[5] = 9;
    memcpy(&mem.bytes[end - sizeof(buf)], buf, sizeof(buf));
    uint8_t t[8];
    const uint32_t magic = 0x314C544D;
    const uint16_t used = sizeof(buf);
    memcpy(&t[0], &magic, 4);
    memcpy(&t[4], &used, 2);
    t[6] = 1;
    t[7] = crc_crc8(t, 7);
    memcpy(&mem.bytes[end], t, 8);

    AP_Mission_Tail tail(mem);
    tail.load(0);
    EXPECT_FALSE(tail.empty());
    const uint8_t a[] {1, 2};
    ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
    EXPECT_TRUE(has(tail, 1, 1, {1, 2}));
    // the unknown entry is still there, and still counted
    EXPECT_EQ(TRAILER + sizeof(buf) + SUPP + 2 + OVERHEAD, tail.reserved_bytes());
    EXPECT_EQ(0, memcmp(&mem.bytes[end - sizeof(buf)], buf, sizeof(buf)));
    tail.drop_from(0);
    // it is not ours to remove
    EXPECT_EQ(TRAILER + sizeof(buf), tail.reserved_bytes());
}

// random operations against a model, with reloads
TEST(MissionTail, RandomOperations)
{
    std::mt19937 rng(12345);
    MemBackend mem(SIZE);
    std::unique_ptr<AP_Mission_Tail> tail(new AP_Mission_Tail(mem));
    tail->load(0);

    struct Item {
        uint16_t crc;
        std::vector<uint8_t> data;
    };
    std::map<uint16_t, Item> model;
    const uint32_t records_end = 60;

    for (int step = 0; step < 20000; step++) {
        const uint16_t index = rng() % 12;
        switch (rng() % 10) {
        case 0 ... 5: {
            Item item;
            item.crc = rng();
            item.data.resize(rng() % (AP_Mission_Tail::MAX_SUPPLEMENT_DATA + 1));
            for (auto &b : item.data) { b = rng(); }
            if (tail->set_supplement(index, item.crc, item.data.data(), item.data.size(), records_end)) {
                model[index] = item;
            } else {
                // a refused write leaves the item as it was
                ASSERT_LE(tail->reserved_bytes(), SIZE - records_end);
            }
            break;
        }
        case 6:
        case 7:
            tail->drop_supplement(index);
            model.erase(index);
            break;
        case 8:
            tail->drop_from(index);
            model.erase(model.lower_bound(index), model.end());
            break;
        default:
            tail.reset(new AP_Mission_Tail(mem));
            tail->load(records_end);
            break;
        }
        ASSERT_LE(records_end + tail->reserved_bytes(), SIZE);
        for (uint16_t i = 0; i < 12; i++) {
            auto it = model.find(i);
            if (it != model.end()) {
                ASSERT_TRUE(has(*tail, i, it->second.crc, it->second.data)) << "step " << step;
            } else {
                uint8_t d[AP_Mission_Tail::MAX_SUPPLEMENT_DATA];
                // an item which isn't in the model has no supplement for any CRC we try
                for (uint16_t crc : {0, 1, 0xFFFF}) {
                    uint8_t l2;
                    ASSERT_FALSE(tail->find_supplement(i, crc, d, l2)) << "step " << step;
                }
            }
        }
    }
    for (auto &kv : model) {
        tail->drop_supplement(kv.first);
    }
    EXPECT_TRUE(tail->empty());
}

TEST(MissionTail, Clear)
{
    MemBackend mem(SIZE);
    AP_Mission_Tail tail(mem);
    tail.load(0);
    const uint8_t a[] {1, 2};
    ASSERT_TRUE(tail.set_supplement(1, 1, a, sizeof(a), 100));
    tail.clear();
    EXPECT_TRUE(tail.empty());
    AP_Mission_Tail again(mem);
    again.load(0);
    EXPECT_TRUE(again.empty());
}

AP_GTEST_MAIN()
