// Python's random.Random (CPython 3.11, Mersenne Twister) reproduced bit for bit, for the parts the simulator uses:
// seeding from an integer, random(), getrandbits(k <= 32), randrange(n) and sample(range(n), k). With it a run makes
// the same random choices as a Python program with the same seed.
//
// The generator is a translation of mt19937ar.c by Takuji Nishimura and Makoto Matsumoto (BSD 3-clause), as used in
// CPython's Modules/_randommodule.c; sample() and randrange() follow CPython's Lib/random.py (PSF licence).
// Both notices are in licences/.
#pragma once
#include <cmath>
#include <cstdint>
#include <unordered_set>
#include <vector>

struct PyRandom {
    uint32_t mt[624];
    int mti = 625;

    explicit PyRandom(uint64_t seed) {
        std::vector<uint32_t> key;
        uint64_t s = seed;
        if (s == 0) key.push_back(0);
        while (s) {
            key.push_back((uint32_t)(s & 0xffffffffu));
            s >>= 32;
        }
        init_by_array(key);
    }
    void init_genrand(uint32_t s) {
        mt[0] = s;
        for (mti = 1; mti < 624; mti++)
            mt[mti] = 1812433253u * (mt[mti - 1] ^ (mt[mti - 1] >> 30)) + (uint32_t)mti;
    }
    void init_by_array(const std::vector<uint32_t>& key) {
        init_genrand(19650218u);
        int i = 1, j = 0, klen = (int)key.size();
        int k = 624 > klen ? 624 : klen;
        for (; k; k--) {
            mt[i] = (mt[i] ^ ((mt[i - 1] ^ (mt[i - 1] >> 30)) * 1664525u)) + key[j] + (uint32_t)j;
            i++; j++;
            if (i >= 624) { mt[0] = mt[623]; i = 1; }
            if (j >= klen) j = 0;
        }
        for (k = 623; k; k--) {
            mt[i] = (mt[i] ^ ((mt[i - 1] ^ (mt[i - 1] >> 30)) * 1566083941u)) - (uint32_t)i;
            i++;
            if (i >= 624) { mt[0] = mt[623]; i = 1; }
        }
        mt[0] = 0x80000000u;
    }
    uint32_t genrand() {
        static const uint32_t mag01[2] = {0x0u, 0x9908b0dfu};
        uint32_t y;
        if (mti >= 624) {
            int kk;
            for (kk = 0; kk < 624 - 397; kk++) {
                y = (mt[kk] & 0x80000000u) | (mt[kk + 1] & 0x7fffffffu);
                mt[kk] = mt[kk + 397] ^ (y >> 1) ^ mag01[y & 0x1u];
            }
            for (; kk < 623; kk++) {
                y = (mt[kk] & 0x80000000u) | (mt[kk + 1] & 0x7fffffffu);
                mt[kk] = mt[kk + (397 - 624)] ^ (y >> 1) ^ mag01[y & 0x1u];
            }
            y = (mt[623] & 0x80000000u) | (mt[0] & 0x7fffffffu);
            mt[623] = mt[396] ^ (y >> 1) ^ mag01[y & 0x1u];
            mti = 0;
        }
        y = mt[mti++];
        y ^= (y >> 11);
        y ^= (y << 7) & 0x9d2c5680u;
        y ^= (y << 15) & 0xefc60000u;
        y ^= (y >> 18);
        return y;
    }
    double random() {
        uint32_t a = genrand() >> 5, b = genrand() >> 6;
        return (a * 67108864.0 + b) * (1.0 / 9007199254740992.0);
    }
    uint32_t getrandbits(int k) { return genrand() >> (32 - k); }   // 1 <= k <= 32
    static int bit_length(uint32_t n) { int k = 0; while (n) { k++; n >>= 1; } return k; }
    int randbelow(int n) {
        int k = bit_length((uint32_t)n);
        uint32_t r = getrandbits(k);
        while (r >= (uint32_t)n) r = getrandbits(k);
        return (int)r;
    }
    int randrange(int n) { return randbelow(n); }
    std::vector<int> sample_range(int n, int k) {
        std::vector<int> result(k);
        long long setsize = 21;
        if (k > 5) {
            int e = (int)std::ceil(std::log((double)k * 3) / std::log(4.0));
            setsize += 1LL << (2 * e);
        }
        if (n <= setsize) {
            std::vector<int> pool(n);
            for (int i = 0; i < n; i++) pool[i] = i;
            for (int i = 0; i < k; i++) {
                int j = randbelow(n - i);
                result[i] = pool[j];
                pool[j] = pool[n - i - 1];
            }
        } else {
            std::unordered_set<int> selected;
            for (int i = 0; i < k; i++) {
                int j = randbelow(n);
                while (selected.count(j)) j = randbelow(n);
                selected.insert(j);
                result[i] = j;
            }
        }
        return result;
    }
};
