// THE SPOT BOOK (ADR-0576/0577): one record of who is using which spot. A spot is booked by one holder at a time; a
// group's layout finds a party seats side by side; a vehicle's seats as its model has them are rows the book can
// fill in its own order.
#include "test_framework.h"

#include "../src/engine/procgen/vehicle/car_interior.h"
#include "../src/engine/procgen/vehicle/train_mesh.h"
#include "../src/engine/spot_book.h"

#include <set>

using namespace engine;

TEST_CASE(spot_book_one_holder_a_spot_and_slots_that_stay) {
    SpotBook book;
    const SpotGroup g{Entity{3, 1}, 7};
    const SpotKey a{g, 0}, b{g, 1};
    CHECK(book.holderOf(a) == SpotBook::kFree);
    CHECK(book.book(a, 5));
    CHECK(book.book(a, 5));                     // (already theirs)
    CHECK(!book.book(a, SpotBook::kPlayer));    // (someone else's)
    CHECK(book.takenByOther(a, SpotBook::kPlayer));
    CHECK(book.book(b, SpotBook::kPlayer));
    CHECK(book.playerHolds().size() == 1);
    const uint32_t slot = book.slotOf(a);
    CHECK(book.holderAt(slot) == 5);
    book.release(a, SpotBook::kPlayer);         // (not theirs: nothing)
    CHECK(book.holderOf(a) == 5);
    book.release(a, 5);
    CHECK(book.holderOf(a) == SpotBook::kFree);
    CHECK(book.slotOf(a) == slot);              // (a spot keeps its slot)
    book.release(b, SpotBook::kPlayer);
    CHECK(book.playerHolds().empty());
    CHECK(book.booked() == 0);
}

TEST_CASE(spot_book_finds_a_party_seats_side_by_side_in_a_row) {
    SpotBook book;
    const SpotGroup bench{Entity{1, 1}, 0};
    book.setSpotCount(bench, 4);
    std::vector<uint32_t> two;
    CHECK(book.adjacentFree(bench, 2, two) && two == std::vector<uint32_t>({0, 1}));
    CHECK(book.book({bench, 1}, 9));
    two.clear();
    CHECK(book.adjacentFree(bench, 2, two) && two == std::vector<uint32_t>({2, 3}));
    std::vector<uint32_t> three;
    CHECK(!book.adjacentFree(bench, 3, three));
    std::vector<uint32_t> freeNow;
    book.freeIn(bench, freeNow);
    CHECK(freeNow == std::vector<uint32_t>({0, 2, 3}));
    std::vector<std::pair<uint32_t, int32_t>> who;
    book.whoIn(bench, who);
    CHECK(who.size() == 1 && who[0].first == 1 && who[0].second == 9);
    // (a spot number that is no body's spot -- a prefab's door -- is skipped)
    const SpotGroup prefab{Entity{2, 1}, 4};
    book.setLayout(prefab, {{-1, 0}, {0, 0}, {0, 1}});
    two.clear();
    CHECK(book.adjacentFree(prefab, 2, two) && two == std::vector<uint32_t>({1, 2}));
    // first free in an order
    CHECK(book.bookFirstFree(bench, {1, 3, 0}, 4) == 3);
}

TEST_CASE(a_bus_and_a_train_coach_say_which_row_each_seat_is_in) {
    // a city bus's saloon: every seat has a row; a pair is a row of two side by side
    CabinSpace cabin;
    cabin.frontZ = 5.5;
    cabin.rearZ = -5.5;
    cabin.halfWidth = 1.2;
    cabin.floorY = 0.4;
    cabin.roofY = 2.6;
    InteriorParams ip;
    ip.rows = 0;
    std::vector<Vec3> seats;
    std::vector<std::array<int, 2>> rows;
    Vec3 sgrp;
    buildCarInterior(cabin, ip, &sgrp, &seats, nullptr, nullptr, nullptr, &rows);
    CHECK(!seats.empty());
    CHECK(rows.size() == seats.size());
    std::set<std::array<int, 2>> distinct(rows.begin(), rows.end());
    CHECK(distinct.size() == rows.size());   // (no two seats in one place of one row)
    SpotBook book;
    const SpotGroup bus{Entity{9, 1}, 0};
    std::vector<SpotPlace> places;
    for (const std::array<int, 2>& r : rows) places.push_back({static_cast<int16_t>(r[0]), static_cast<int16_t>(r[1])});
    book.setLayout(bus, places);
    std::vector<uint32_t> two;
    CHECK(book.adjacentFree(bus, 2, two));
    CHECK(two.size() == 2 && rows[two[0]][0] == rows[two[1]][0]);
    std::vector<uint32_t> five;
    CHECK(book.adjacentFree(bus, 5, five));   // (the back bench)
    // a train's coach: the same
    TrainBodySpec spec;
    const TrainBodyMesh coach = buildTrainCarriage(spec);
    CHECK(!coach.seats.empty());
    CHECK(coach.seatRows.size() == coach.seats.size());
    std::printf("    [spots] a bus: %zu seats in %zu places; a coach: %zu seats\n", seats.size(), distinct.size(), coach.seats.size());
}
