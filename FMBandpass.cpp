/*
 *   Copyright (C) 2020 by Jonathan Naylor G4KLX
 *   Copyright (C) 2026 by Cort Buffington N0MJS
 *
 *   This program is free software; you can redistribute it and/or modify
 *   it under the terms of the GNU General Public License as published by
 *   the Free Software Foundation; either version 2 of the License, or
 *   (at your option) any later version.
 *
 *   This program is distributed in the hope that it will be useful,
 *   but WITHOUT ANY WARRANTY; without even the implied warranty of
 *   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *   GNU General Public License for more details.
 *
 *   You should have received a copy of the GNU General Public License
 *   along with this program; if not, write to the Free Software
 *   Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
 */

#include "Config.h"

#if defined(MODE_FM)

#include "Globals.h"
#include "FMBandpass.h"

CFMBandpass::CFMBandpass() :
m_stage1(  724,   1448,   724, 32768, -37895, 21352),
m_stage2(32768,      0,-32768, 32768, -50339, 19052),
m_stage3(32768, -65536, 32768, 32768, -64075, 31460),
m_biquadFilter(nullptr)
{
}

void CFMBandpass::init(float gain) {
  //
  // Bandpass Filter
  //
  const float fm_bandpass_cheby_coeffs_24k_origin[] = 
  {
      0.022094727, 0.044189453, 0.022094727, 1.156463623, -0.651611328,
      1.0, 0, -1.0, 1.536224365, -0.581420898,
      1.0, -2.0, 1.0, 1.955413818, -0.960083008
  };

  // --- 5th order low pass filter(elliptic) for modem 24khz/8khz resampler
  // --  low_pass=3000, low_stop=3400, atten=60, fs=2400hz
  const float fm_lowpass_elliptic_coeffs_3000_24k_5stages[] = 
  {
    0.1492353666f,  -0.0206766934f,   0.1492353666f,   0.7222059602f,  -0.0000000000f, // Stage 0
    0.0982330322f,   0.0982330322f,   0.0000000000f,   1.4286012985f,  -0.6250673630f, // Stage 1
    0.4100695766f,  -0.4205254015f,   0.4100695766f,   1.4025396234f,  -0.8021533750f, // Stage 2
    0.7085861817f,  -0.8872034893f,   0.7085861817f,   1.3890781041f,  -0.9190469782f, // Stage 3
    0.8560649391f,  -1.1261360211f,   0.8560649391f,   1.3930387262f,  -0.9790325782f, // Stage 4
  };

  delete m_biquadFilter;
  m_biquadFilter = new CBiquadCascadeFilter(fm_lowpass_elliptic_coeffs_3000_24k_5stages, 5, 5, gain);
}

CFMBandpass::~CFMBandpass()
{
  delete m_biquadFilter;
}

void CFMBandpass::reset()
{
  m_stage1.reset();
  m_stage2.reset();
  m_stage3.reset();

  if (m_biquadFilter)
    m_biquadFilter->reset();
}

// keep the fractional bits between the stages, round once at the end
q15_t CFMBandpass::filter(q15_t in)
{
  if (m_biquadFilter) {
    float32_t inputf = (float)in / 2048.f;
    float32_t outputf = m_biquadFilter->filter(inputf);

    q31_t tmp = (q31_t) (outputf * 2048.f + 0.5);
    q15_t output = (q15_t)__SSAT(tmp, 12);

    return output;
  }

  q31_t out = m_stage3.filter(m_stage2.filter(m_stage1.filter(q31_t(in) << FM_FILTER_FRAC_BITS)));

  return q15_t(__SSAT((out + (1 << (FM_FILTER_FRAC_BITS - 1))) >> FM_FILTER_FRAC_BITS, 16));
}

#endif

