// INTEGER ARITHMETIC THAT HOLDS FOR NEGATIVE NUMBERS. GLSL leaves `%` undefined when an operand is negative, and this
// driver takes it as unsigned: (2^32 - 26) % 24 = 14, not 22. Every wrap of a signed index (a grid's toroidal slots, a
// ring buffer) goes through floorMod: the remainder that is always in 0..n-1, as Python's % gives.
#ifndef INT_MATH_GLSL
#define INT_MATH_GLSL
int floorMod(int a, int n) { return a - n * int(floor(float(a) / float(n))); }
ivec2 floorMod(ivec2 a, ivec2 n) { return a - n * ivec2(floor(vec2(a) / vec2(n))); }
ivec3 floorMod(ivec3 a, ivec3 n) { return a - n * ivec3(floor(vec3(a) / vec3(n))); }
#endif
