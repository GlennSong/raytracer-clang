// WHAT THE CLOUDS' PASSES ARE GIVEN (src/renderer/cloud_march_params.h), the one copy both backends fill their march from:
// the history finds last frame's cloud where it was, and starts afresh after a cut; the ground's shadow needs a map.

#include "test_framework.h"
#include "../src/renderer/cloud_march_params.h"

#include <set>
#include <utility>

using namespace engine;

namespace {

// Where a point lands on the screen, by a matrix as the shaders hold it (column by column)
Vec3 project(const float (&m)[16], const Vec3& p) {
    double c[4];
    for (int r = 0; r < 4; ++r) c[r] = m[r] * p.x + m[4 + r] * p.y + m[8 + r] * p.z + m[12 + r];
    return Vec3(c[0] / c[3], c[1] / c[3], c[2] / c[3]);
}

CloudView viewFrom(const Vec3& eye, const Vec3& toward) {
    CloudView v;
    v.eye = eye;
    v.clipFromOffset = Mat4::perspective(1.0, 1.6, 0.5, 20000.0) * Mat4::lookAt(Vec3(0, 0, 0), toward, Vec3(0, 1, 0));
    return v;
}

}  // namespace

TEST_CASE(cloud_history_finds_a_cloud_where_last_frame_drew_it) {
    const Vec3 cloud(5200.0, 1800.0, -8100.0), firstEye(4000.0, 60.0, -2000.0), nextEye(4003.0, 61.0, -2006.0);
    CloudHistory history;
    const VolumetricCloudParams clouds;
    const CloudView first = viewFrom(firstEye, Vec3(0.2, 0.25, -1.0)), next = viewFrom(nextEye, Vec3(0.25, 0.22, -1.0));

    const CloudMarchParams a = cloudMarchParams(clouds, first, history);
    CHECK(a.frame[1] == 0.0f);   // nothing to blend with yet
    const Vec3 drawnAt = project(a.prevViewProjection, cloud - firstEye);   // (with no last frame: this one's own)

    const CloudMarchParams b = cloudMarchParams(clouds, next, history);
    CHECK(b.frame[1] > 0.0f);
    CHECK(b.frame[0] != a.frame[0]);   // the march starts elsewhere each frame, which the blend averages
    const Vec3 lookedFor = project(b.prevViewProjection, cloud - nextEye);
    CHECK(std::abs(lookedFor.x - drawnAt.x) < 1e-5);
    CHECK(std::abs(lookedFor.y - drawnAt.y) < 1e-5);

    // clip -> the offset from the camera undoes the view it was made from
    const Vec3 there = cloud - nextEye;
    const Vec3 back = project(b.invViewProjection, next.clipFromOffset.transformPoint(there));
    CHECK((normalize(back) - normalize(there)).length() < 1e-4);
}

TEST_CASE(cloud_history_starts_afresh_after_a_cut) {
    CloudHistory history;
    const VolumetricCloudParams clouds;
    const Vec3 ahead(0.0, 0.2, -1.0);
    cloudMarchParams(clouds, viewFrom(Vec3(0, 50, 0), ahead), history);
    CHECK(cloudMarchParams(clouds, viewFrom(Vec3(0, 50, -3), ahead), history).frame[1] > 0.0f);
    CHECK(cloudMarchParams(clouds, viewFrom(Vec3(900, 50, 0), ahead), history).frame[1] == 0.0f);   // a teleport
    CHECK(cloudMarchParams(clouds, viewFrom(Vec3(900, 50, 0), ahead), history).frame[1] > 0.0f);
    history.valid = false;   // new pictures, or a level load
    CHECK(cloudMarchParams(clouds, viewFrom(Vec3(900, 50, 0), ahead), history).frame[1] == 0.0f);

    CloudView headset = viewFrom(Vec3(900, 50, 0), ahead);
    headset.keepHistory = false;
    const CloudMarchParams eye = cloudMarchParams(clouds, headset, history);
    CHECK(eye.frame[1] == 0.0f);
    CHECK(eye.frame[0] == 0.0f);   // nothing averages the march's offsets there, so they hold still
}

TEST_CASE(cloud_shadow_needs_a_map_and_the_deck) {
    VolumetricCloudParams clouds;
    clouds.shadow = 0.8f;
    clouds.types[1].base = 1000.0f;
    clouds.types[1].top = 1600.0f;
    clouds.types[2].base = clouds.types[2].top = 700.0f;
    const CloudMapRect map = cloudMapRect(true, -4000.0, 2000.0, 8000.0f), none = cloudMapRect(false, 0.0, 0.0, 0.0f);
    CHECK(cloudShadowParams(clouds, none, true).rect[3] == 0.0f);
    CHECK(cloudShadowParams(clouds, map, false).rect[3] == 0.0f);
    const CloudShadowParams s = cloudShadowParams(clouds, map, true);
    CHECK(s.rect[3] == 0.8f);
    CHECK(s.rect[0] == -4000.0f);
    CHECK(s.rect[2] == 1.0f / 8000.0f);
    CHECK(s.typeMid[1] == 1300.0f);
    CHECK(s.typeMid[2] < s.typeBase[2]);   // no span: the shader passes it over
}

// THE SUN'S RAYS (ADR-0798): there with the physical sky while its light is up, and gone when it sets
TEST_CASE(cloud_march_sun_rays_follow_the_sun) {
    VolumetricCloudParams clouds;
    PhysicalSkyFrame sky;
    sky.enabled = true;
    sky.lightGround = Vec3(2, 2, 2);
    sky.lightSharp = 0.4f;
    const auto rays = [&](const Vec3& toSun, const PhysicalSkyFrame* frame) {
        CloudHistory history;
        CloudView view = viewFrom(Vec3(0, 50, 0), Vec3(0, 0, -1));
        view.sunDirection = toSun;
        view.physicalSky = frame;
        return cloudMarchParams(clouds, view, history);
    };
    const CloudMarchParams up = rays(normalize(Vec3(0, 1, 1)), &sky);
    CHECK(up.raySun[3] > 0.0f);
    CHECK(std::abs(up.raySun[0] - 2.0f) < 1e-5f);
    CHECK(up.sunMapCount[1] == sky.lightSharp);
    CHECK(rays(normalize(Vec3(0, -0.1, 1)), &sky).raySun[3] == 0.0f);
    CHECK(rays(normalize(Vec3(0, 1, 1)), nullptr).raySun[3] == 0.0f);
}

TEST_CASE(every_cloud_ray_gets_its_turn) {
    for (int every : {1, 2, 4}) {
        std::set<std::pair<uint32_t, uint32_t>> seen;
        for (uint64_t frame = 100; frame < 100 + static_cast<uint64_t>(every); ++frame) {
            const CloudTurn t = cloudTurn(every, frame);
            CHECK(t.block[0] * t.block[1] == static_cast<uint32_t>(every));
            CHECK(t.pixel[0] < t.block[0] && t.pixel[1] < t.block[1]);
            seen.insert({t.pixel[0], t.pixel[1]});
        }
        CHECK(seen.size() == static_cast<std::size_t>(every));
    }
}
