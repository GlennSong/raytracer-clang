// THE FRAME'S BRIGHTNESS, METERED (ADR-0368, src/renderer/luminance_meter.h): the reading both backends take from their
// histogram -- the middle's mean, the highlights, both back out of the exposure the frame was drawn with.

#include "test_framework.h"
#include "../src/renderer/luminance_meter.h"

using namespace engine;

TEST_CASE(luminance_meter_reads_the_middle_and_the_highlights) {
    uint32_t bins[LuminanceMeter::BINS] = {};
    LuminanceReading r;
    CHECK(!readLuminance(bins, 0.35f, 0.95f, 1.0f, r));   // nothing counted

    // a night street: half of it black, most of the rest at one brightness, a few lamps
    bins[0] = 500;
    bins[30] = 460;
    bins[60] = 40;
    CHECK(readLuminance(bins, 0.5f, 0.95f, 1.0f, r));
    CHECK(std::abs(r.meanLog2 - LuminanceMeter::binCentre(30)) < 1e-4);        // neither the black nor the lamps in it
    CHECK(std::abs(r.highlightLog2 - LuminanceMeter::binCentre(60)) < 1e-4);   // the lamps are the brightest 3%

    // a city from outside it: its lights are half a hundredth of the picture, under the 3% but not under every share
    {
        uint32_t far[LuminanceMeter::BINS] = {};
        far[10] = 99500;
        far[50] = 500;
        LuminanceReading c;
        CHECK(readLuminance(far, 0.1f, 0.97f, 1.0f, c));
        CHECK(std::abs(c.highlightLog2 - LuminanceMeter::binCentre(10)) < 1e-4);
        CHECK(std::abs(c.lightsLog2[0] - LuminanceMeter::binCentre(10)) < 1e-4);   // 1%: not yet
        CHECK(std::abs(c.lightsLog2[1] - LuminanceMeter::binCentre(50)) < 1e-4);   // 0.3%: the lights
        CHECK(std::abs(c.lightsLog2[3] - LuminanceMeter::binCentre(50)) < 1e-4);
    }

    // the same scene drawn 8 times brighter fills bins three stops up; the reading is of the scene, so it holds
    CHECK(!readLuminance(bins, 0.5f, 0.95f, 0.0f, r));   // (a frame drawn with no exposure says nothing)
    LuminanceReading brighter;
    CHECK(readLuminance(bins, 0.5f, 0.95f, 8.0f, brighter));
    CHECK(std::abs(brighter.meanLog2 - (LuminanceMeter::binCentre(30) - 3.0)) < 1e-4);

    // shares the wrong way round still leave a sliver to read, never a division by nothing
    CHECK(readLuminance(bins, 0.9f, 0.1f, 1.0f, r));
}

TEST_CASE(luminance_meter_centre_weight_is_held_to_what_the_shader_counts) {
    CHECK(LuminanceMeter::centreWeight16(0.0f) == 0);
    CHECK(LuminanceMeter::centreWeight16(1.5f) == 24);
    CHECK(LuminanceMeter::centreWeight16(99.0f) == 240);
}
