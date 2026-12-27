// dsp_model.h: the AICA DSP, one sample at a time: caique's sample model (model/sample-model/aica_model.cpp dsp_step,
// model/src/dsp_float.h; https://github.com/skmp caique-rtl, Copyright 2026 Stefanos Kornilios Mitsis Poiitidis, MIT
// licence) without the chip's bus slots (a playing channel's slot, other masters' reads in the latch) and TESTB0, as
// rtl/aica_dsp.sv. The registers as the CPUs write them (0x2804, 0x3000-0x45BF, 16 bits each at a 4-byte stride).
#pragma once
#include <cstdint>
#include <vector>

namespace aicadsp {

static inline int32_t sext(int32_t v, int b) { return (int32_t)((uint32_t)v << (32 - b)) >> (32 - b); }
static inline int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

static inline uint16_t pack(int32_t val) {
    int sign = (val >> 23) & 1;
    uint32_t temp = (uint32_t)(val ^ (val << 1)) & 0xFFFFFF;
    int exponent = 0;
    for (int k = 0; k < 12; k++) {
        if (temp & 0x800000) break;
        temp <<= 1;
        exponent++;
    }
    if (exponent < 12) val = (int32_t)(((uint32_t)val << exponent) & 0x3FFFFF);
    else val = (int32_t)((uint32_t)val << 11);
    val >>= 11;
    val &= 0x7FF;
    return (uint16_t)(val | (sign << 15) | (exponent << 11));
}

static inline int32_t unpack(uint16_t f) {
    int sign = (f >> 15) & 1, exponent = (f >> 11) & 0xF, mantissa = f & 0x7FF;
    int32_t v = (sign << 23) | (mantissa << 11);
    if (exponent > 11) { exponent = 11; v |= sign << 22; }
    else v |= (sign ^ 1) << 22;
    v = (int32_t)((uint32_t)v << 8) >> 8;
    return v >> exponent;
}

struct Dsp {
    uint16_t rbpl = 0;
    uint16_t mpro[128][4] = {};
    uint16_t coef[128] = {};        // bits 15:3 as written
    uint16_t madrs[64] = {};
    int32_t temp[128] = {}, mems[32] = {};
    int16_t efreg[16] = {};
    int32_t ACC = 0, FRC_REG = 0, Y_REG = 0;
    uint32_t ADRS_REG = 0, MDEC_CT = 1;
    uint16_t latch = 0, cp = 0, memval = 0;
    uint8_t nofl_pipe[2] = {};
    long memOps = 0;

    // a CPU write (16 bits) at register byte offset a
    void write(uint32_t a, uint16_t v) {
        if (a == 0x2804) rbpl = v;
        else if (a >= 0x3000 && a < 0x3200) coef[(a >> 2) & 127] = v & 0xFFF8;
        else if (a >= 0x3200 && a < 0x3300) madrs[(a >> 2) & 63] = v;
        else if (a >= 0x3400 && a < 0x3C00) mpro[((a - 0x3400) >> 4) & 127][(a >> 2) & 3] = v;
        else if (a >= 0x4000 && a < 0x4400) {
            int i = (a >> 3) & 127;
            if (a & 4) temp[i] = sext((temp[i] & 0xFF) | (v << 8), 24);
            else temp[i] = sext((temp[i] & ~0xFF) | (v & 0xFF), 24);
        } else if (a >= 0x4400 && a < 0x4500) {
            int i = (a >> 3) & 31;
            if (a & 4) mems[i] = sext((mems[i] & 0xFF) | (v << 8), 24);
        } else if (a >= 0x4580 && a < 0x45C0) efreg[(a >> 2) & 15] = (int16_t)v;
    }

    // one sample: mixs the voices' 16 sends (20 bits), ram sound RAM (bytes)
    void step(const int32_t *mixs, std::vector<uint8_t>& ram) {
        const uint32_t RBP = (rbpl & 0xFFF) * 2048u;
        const uint32_t RBL = (8192u << ((rbpl >> 13) & 3)) - 1;
        const uint32_t ramMask = (uint32_t)ram.size() - 1;
        for (int s = 0; s < 128; s++) {
            const uint16_t *w = mpro[s];
            const uint32_t TRA = (w[0] >> 9) & 0x7F, TWT = (w[0] >> 8) & 1, TWA = (w[0] >> 1) & 0x7F;
            const uint32_t XSEL = (w[1] >> 15) & 1, YSEL = (w[1] >> 13) & 3, IRA = (w[1] >> 7) & 0x3F;
            const uint32_t IWT = (w[1] >> 6) & 1, IWA = (w[1] >> 1) & 0x1F;
            const uint32_t TABLE = (w[2] >> 15) & 1, MWT = (w[2] >> 14) & 1, MRD = (w[2] >> 13) & 1;
            const uint32_t EWT = (w[2] >> 12) & 1, EWA = (w[2] >> 8) & 0xF, ADRL = (w[2] >> 7) & 1;
            const uint32_t FRCL = (w[2] >> 6) & 1, SHIFT = (w[2] >> 4) & 3, YRL = (w[2] >> 3) & 1;
            const uint32_t NEGB = (w[2] >> 2) & 1, ZERO = (w[2] >> 1) & 1, BSEL = w[2] & 1;
            const uint32_t NOFL = (w[3] >> 15) & 1, MASA = (w[3] >> 9) & 0x3F, ADREB = (w[3] >> 8) & 1;
            const uint32_t NXADR = (w[3] >> 7) & 1;

            if (s & 1) memval = cp;
            int32_t INPUTS;
            if (IRA <= 0x1F) INPUTS = mems[IRA];
            else if (IRA <= 0x2F) INPUTS = (mixs[IRA - 0x20] & 0xFFFFF) << 4;
            else INPUTS = 0;
            INPUTS = sext(INPUTS, 24);
            if (IWT) mems[IWA] = nofl_pipe[1] ? sext((int32_t)memval << 8, 24) : unpack(memval);

            int32_t SHIFTED;
            switch (SHIFT) {
            case 0: SHIFTED = clampi(ACC, -0x800000, 0x7FFFFF); break;
            case 1: SHIFTED = clampi(ACC * 2, -0x800000, 0x7FFFFF); break;
            case 2: SHIFTED = sext(ACC * 2, 24); break;
            default: SHIFTED = sext(ACC, 24); break;
            }
            const int32_t tempr = temp[(TRA + MDEC_CT) & 0x7F];
            int32_t B = ZERO ? 0 : BSEL ? ACC : tempr;
            if (NEGB) B = -B;
            const int32_t X = XSEL ? INPUTS : tempr;
            int32_t Y;
            switch (YSEL) {
            case 0: Y = sext(FRC_REG, 13); break;
            case 1: Y = sext(coef[s] >> 3, 13); break;
            case 2: Y = sext(Y_REG >> 11, 13); break;
            default: Y = (Y_REG >> 4) & 0xFFF; break;
            }
            if (YRL) Y_REG = INPUTS;
            ACC = sext((int32_t)(((int64_t)X * Y) >> 12) + B, 26);

            if (TWT) temp[(TWA + MDEC_CT) & 0x7F] = SHIFTED;
            if (FRCL) FRC_REG = SHIFT == 3 ? (SHIFTED & 0xFFF) : ((SHIFTED >> 11) & 0x1FFF);

            if (MWT || MRD) {
                uint32_t ADDR = madrs[MASA];
                if (ADREB) ADDR += (uint32_t)sext((int32_t)ADRS_REG, 12);
                if (NXADR) ADDR++;
                if (!TABLE) ADDR = (ADDR + MDEC_CT) & RBL;
                else ADDR &= 0xFFFF;
                const uint32_t ba = ((ADDR << 1) + RBP) & ramMask;
                if (MWT) {
                    const uint16_t v = NOFL ? (uint16_t)(SHIFTED >> 8) : pack(SHIFTED);
                    ram[ba] = (uint8_t)v;
                    ram[ba + 1] = (uint8_t)(v >> 8);
                } else latch = (uint16_t)(ram[ba] | (ram[ba + 1] << 8));
                memOps++;
            }
            if (s & 1) cp = latch;
            if (ADRL) ADRS_REG = SHIFT == 3 ? ((SHIFTED >> 12) & 0xFFF) : ((uint32_t)(INPUTS >> 16) & 0xFFF);
            if (EWT) efreg[EWA] = (int16_t)(SHIFTED >> 8);
            nofl_pipe[1] = nofl_pipe[0];
            nofl_pipe[0] = (uint8_t)NOFL;
        }
        MDEC_CT = (MDEC_CT - 1) & 0xFFFF;
    }
};

}  // namespace aicadsp
