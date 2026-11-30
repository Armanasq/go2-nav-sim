/*
Copyright (c) 2019-2020, Juan Miguel Jimeno
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of the copyright holder nor the names of its
      contributors may be used to endorse or promote products derived
      from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#ifndef PHASE_GENERATOR_H
#define PHASE_GENERATOR_H

#include <macros/macros.h>
#include <quadruped_base/quadruped_base.h>

namespace champ
{
    class PhaseGenerator
    {
        public:
            typedef unsigned long int Time;
            static inline Time now() { return time_us(); }

        private:
            champ::QuadrupedBase *base_;

            Time last_time_;
            float phi_;            // stride phase of the reference leg (lf), cycles
            float walk_;           // 0 = trot, 1 = walk, ramped between the two
            bool target_walk_;

            // task 4.15: speed-scheduled gait. Swing time is the upstream constant 0.25 s in both gaits.
            static constexpr float WALK_BELOW = 0.13f;     // m/s, hysteresis band 0.13 .. 0.17 around half the 0.3 m/s limit
            static constexpr float TROT_ABOVE = 0.17f;
            static constexpr float RAMP_S = 2.0f;          // s for a full trot <-> walk change; phases stay continuous
            static constexpr float SWAY_M = 0.04f;         // m amplitude
            static constexpr float WALK_DUTY = 0.75f;      // lateral sequence: three feet always down

        public:
            // stance time in use now (s): the leg controller's Raibert step is stance/2 * v
            float stance_duration_eff;
            // lateral body sway (m, + left) of the walk: with three feet down the centre of mass sits on the diagonal between
            // two of them, so it is moved to the side of the swing legs' absence. Zero in the trot.
            float sway_y;

            PhaseGenerator(champ::QuadrupedBase &base, Time time = now()):
                base_(&base),
                last_time_(0),
                phi_(0.0f),
                walk_(1.0f),
                target_walk_(true),
                stance_duration_eff(base.gait_config.stance_duration),
                sway_y(0.0f),
                has_started(false),
                stance_phase_signal{0.0f,0.0f,0.0f,0.0f},
                swing_phase_signal{0.0f,0.0f,0.0f,0.0f}
            {
            }

            void run(float target_velocity, float step_length, Time time = now())
            {
                const float swing = 0.25f;
                float dt = (last_time_ == 0 || time < last_time_) ? 0.0f : (time - last_time_) / (float)SECONDS_TO_MICROS;
                if(dt > 0.1f) dt = 0.1f;
                last_time_ = time;

                if(target_velocity == 0.0f)
                {
                    phi_ = 0.0f; sway_y = 0.0f;
                    walk_ = 1.0f; target_walk_ = true;      // stand, then start in the walk
                    stance_duration_eff = WALK_DUTY * swing / (1.0f - WALK_DUTY);
                    for(unsigned int i = 0; i < 4; i++)
                    {
                        stance_phase_signal[i] = 0.0f;
                        swing_phase_signal[i] = 0.0f;
                    }
                    return;
                }
                has_started = true;

                if(target_velocity < WALK_BELOW) target_walk_ = true;
                else if(target_velocity > TROT_ABOVE) target_walk_ = false;
                float dw = dt / RAMP_S;
                float goal = target_walk_ ? 1.0f : 0.0f;
                walk_ = (goal > walk_) ? fminf(goal, walk_ + dw) : fmaxf(goal, walk_ - dw);

                float stance_cfg = base_->gait_config.stance_duration;
                float duty_trot = stance_cfg / (stance_cfg + swing);
                float duty = duty_trot + (WALK_DUTY - duty_trot) * walk_;
                float period = swing / (1.0f - duty);
                stance_duration_eff = duty * period;

                phi_ += dt / period;
                phi_ -= floorf(phi_);
                sway_y = walk_ * SWAY_M * sinf(6.2831853f * phi_);
                // phase offsets of lf, rf, lh, rh: trot 0, .5, .5, 0; walk 0, .5, .75, .25
                const float off[4] = {0.0f, 0.5f, 0.5f + 0.25f * walk_, 0.25f * walk_};
                for(int i = 0; i < 4; i++)
                {
                    float p = phi_ - off[i];
                    p -= floorf(p);
                    if(p < duty) { stance_phase_signal[i] = p / duty; swing_phase_signal[i] = 0.0f; }
                    else         { stance_phase_signal[i] = 0.0f; swing_phase_signal[i] = (p - duty) / (1.0f - duty); }
                }
            }

            bool has_started;

            float stance_phase_signal[4];
            float swing_phase_signal[4];
    };
}

#endif