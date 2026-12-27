// tb_vregs.cpp: rtl/aica_vregs.sv against voice.h's update functions and LFO on random registers and LFO states.
// usage: Vaica_vregs [-n voices] [-seed s]
#include "Vaica_vregs.h"
#include "verilated.h"
#include "voice.h"
#include <cstdio>
#include <cstdlib>

static uint64_t rs = 88172645463325252ull;
static uint32_t rnd() { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (uint32_t)rs; }

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    long n = 1000000;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-n")) n = atol(argv[++i]);
        else if (!strcmp(argv[i], "-seed")) rs ^= (uint64_t)atoi(argv[++i]) * 0x9e3779b97f4a7c15ull;
    }
    static aicav::Chip chip;
    chip.ram.assign(1 << 21, 0);
    chip.hwRules = true;    // the RTL's key rate scaling (voice.h, as the chip has it)
    Vaica_vregs *top = new Vaica_vregs;
    long bad = 0, fegOn = 0, reloads = 0, steps = 0;
    for (long k = 0; k < n && bad < 10; k++) {
        aicav::Voice& v = chip.v[0];
        for (int i = 0; i < 18; i++) {
            uint16_t x = (uint16_t)rnd();
            if (i >= 11 && i <= 15 && rnd() % 3 == 0) x |= 0x1ff8;      // FLV at the top often (the filter off)
            if (i == 10 && rnd() % 3 == 0) x = (x & ~0x1f) | 4;          // Q = 4 often
            if (i == 5 && rnd() % 4 == 0) x |= 0x3c00;                   // KRS = 15 often
            v.setR(4 * i, x);
            top->r[i] = x;
        }
        v.updateSA(); v.updateLoop(); v.updateStreamStep(); v.updatePitch(); v.updateAEG(); v.updateFEG();
        v.updateAtts(); v.updateDSPMix();
        // the LFO: from a consistent state, then a reload, a step or nothing
        v.updateLFO();
        v.lfoState = rnd() & 255;
        v.lfoCounter = 1 + rnd() % v.lfoStart;
        v.lfoRecompute();
        const int as = rnd() & 3, fs = rnd() & 3;
        top->aeg_st = as; top->feg_st = fs;
        const int op = rnd() % 3;
        top->lfo_cnt = v.lfoCounter; top->lfo_st = v.lfoState; top->lfo_reload = op == 1; top->lfo_step = op == 2;
        if (op == 1) { v.updateLFO(); reloads++; }
        else if (op == 2) { v.lfoStep(); steps++; }
        top->eval();
        fegOn += v.fegActive;
        bool ok = top->fmt == (uint32_t)v.fmt && top->sa == v.SA && top->lsa == v.LSA && top->lea == v.LEA
            && top->lpctl == v.LPCTL() && top->lpslnk == v.LPSLNK() && top->voff == v.VOFF() && top->rate == v.update_rate
            && top->att_rate == v.attackRate && top->d1_rate == v.d1Rate && top->d2_rate == v.d2Rate && top->rr_rate == v.relRate
            && top->decay2 == v.decay2Value && top->feg_on == v.fegActive && top->att_l == (uint32_t)v.DLAtt
            && top->att_r == (uint32_t)v.DRAtt && top->att_d == (uint32_t)v.DSPAtt && top->isel == (uint32_t)v.ISEL
            && top->n_lfo_cnt == v.lfoCounter && top->n_lfo_st == v.lfoState && top->alfo == (uint32_t)v.alfo
            && top->plfo == (uint32_t)v.plfoStep;
        const uint32_t ar[4] = {v.attackRate, v.d1Rate, v.d2Rate, v.relRate};
        ok = ok && top->aeg_r == ar[as];
        if (v.fegActive) {
            ok = ok && top->feg_r == v.fegRate[fs];
            ok = ok && ((int32_t)(top->q << 19) >> 19) == v.q;
            for (int j = 0; j < 4; j++) ok = ok && top->feg_rate[j] == v.fegRate[j];
        }
        for (int j = 0; j < 5; j++) ok = ok && top->flv[j] == (uint32_t)v.FLV(j);
        if (!ok) {
            if (bad < 5)
                printf("voice %ld: fmt %u/%d sa %06x/%06x rate %u/%u att %u/%u d1 %u/%u feg %d/%d atts %u %u %u / %d %d %d "
                       "lfo %u %u %u %u / %u %u %d %d\n", k, top->fmt, v.fmt, top->sa, v.SA, top->rate, v.update_rate,
                       top->att_rate, v.attackRate, top->d1_rate, v.d1Rate, top->feg_on, v.fegActive, top->att_l, top->att_r,
                       top->att_d, v.DLAtt, v.DRAtt, v.DSPAtt, top->n_lfo_cnt, top->n_lfo_st, top->alfo, top->plfo,
                       v.lfoCounter, v.lfoState, v.alfo, v.plfoStep);
            bad++;
        }
    }
    printf("%ld voices (%ld with the filter on; %ld LFO reloads, %ld LFO steps), %ld differ\n", n, fegOn, reloads, steps, bad);
    delete top;
    return bad ? 1 : 0;
}
