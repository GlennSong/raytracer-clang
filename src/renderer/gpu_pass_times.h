#pragma once

// WHERE A FRAME'S GPU TIME GOES (RT_GPU_TIMES): the arithmetic between a backend's timestamps and the line it logs.
//
// A tile-based GPU works on several passes at once: it sorts one pass's triangles while it shades another's pixels, and
// starts on a frame before the last is finished. Adding up how long each pass was open would count that time twice, so
// each moment is shared equally among the passes at work in it, and a moment the frame before was still busy in is that
// frame's. The shares therefore add up to the time the GPU was busy, with no waiting for the display in it.

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

namespace engine {

struct GpuSpan {
    enum class Part { WHOLE, VERTEX, PIXELS };
    const char* pass;        // a literal: it is kept
    Part part;
    uint64_t begin, end;     // nanoseconds, on the GPU's clock
};

class GpuPassTimes {
public:
    struct Row {
        const char* pass;
        double shareMs = 0;    // of the busy time
        double vertexMs = 0;   // how long each part was open, whatever else ran beside it
        double pixelsMs = 0;
    };

    // One frame's spans, in the order they were encoded. Frames are given in the order the GPU finished them.
    void addFrame(const std::vector<GpuSpan>& spans) {
        struct Work { size_t row; uint64_t begin, end; };
        std::vector<Work> work;
        std::vector<uint64_t> edges;
        uint64_t frameEnd = lastEnd;
        for (const GpuSpan& s : spans) {
            const size_t row = rowOf(s.pass);
            if (s.begin == 0 || s.end <= s.begin || s.end == UNREAD) continue;   // (no such stage, or it was not read)
            const double open = (s.end - s.begin) * MS_PER_NS;
            if (s.part == GpuSpan::Part::VERTEX) table[row].vertexMs += open;
            if (s.part == GpuSpan::Part::PIXELS) table[row].pixelsMs += open;
            const uint64_t begin = std::max(s.begin, lastEnd);
            if (s.end <= begin) continue;
            work.push_back({row, begin, s.end});
            edges.push_back(begin);
            edges.push_back(s.end);
            frameEnd = std::max(frameEnd, s.end);
        }
        std::sort(edges.begin(), edges.end());
        for (size_t i = 1; i < edges.size(); ++i) {
            const uint64_t from = edges[i - 1], to = edges[i];
            if (to == from) continue;
            const auto runs = [&](const Work& w) { return w.begin <= from && w.end >= to; };
            const auto running = std::count_if(work.begin(), work.end(), runs);
            if (running == 0) continue;   // the GPU stood idle
            const double ms = (to - from) * MS_PER_NS;
            busy += ms;
            for (const Work& w : work)
                if (runs(w)) table[w.row].shareMs += ms / static_cast<double>(running);
        }
        lastEnd = frameEnd;
        ++count;
    }

    const std::vector<Row>& rows() const { return table; }   // summed over the frames, in the order first seen
    double busyMs() const { return busy; }
    int frames() const { return count; }

    // Start a new average. Where the last frame ended is kept: the next one may already have begun.
    void restart() {
        table.clear();
        busy = 0;
        count = 0;
    }

private:
    static constexpr uint64_t UNREAD = ~0ull;   // what a driver leaves for a timestamp it could not take
    static constexpr double MS_PER_NS = 1e-6;

    size_t rowOf(const char* pass) {
        for (size_t i = 0; i < table.size(); ++i)
            if (std::strcmp(table[i].pass, pass) == 0) return i;
        table.push_back({pass});
        return table.size() - 1;
    }

    std::vector<Row> table;
    double busy = 0;
    int count = 0;
    uint64_t lastEnd = 0;
};

}  // namespace engine
