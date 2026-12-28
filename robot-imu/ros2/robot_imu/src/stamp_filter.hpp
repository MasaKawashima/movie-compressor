// The board samples at a steady rate, but USB and the scheduler deliver frames late and in bunches.
// Tracks the board's clock through the sequence number, so the stamps are evenly spaced.
#pragma once
#include <cstdint>

class StampFilter {
 public:
  void reset() { *this = {}; }

  // arrival in ns; frames = sequence steps since the previous call. Strictly increasing result.
  int64_t stamp(int64_t arrival, int frames) {
    if (anchor_ == 0) {
      restart(arrival);
    } else {
      count_ += frames;
      double error = 0;
      if (period_ > 0) {
        estimate_ += period_ * frames;
        error = static_cast<double>(arrival - base_) - estimate_;
        estimate_ += 0.02 * error;
      }
      if (error > 50e6 || error < -50e6) {  // host clock step, or the board restarted
        restart(arrival);
      } else if (arrival - anchor_ >= 1000000000) {
        const double measured = static_cast<double>(arrival - anchor_) / count_;
        if (period_ == 0) base_ = arrival, estimate_ = 0;
        period_ = period_ == 0 ? measured : period_ + 0.2 * (measured - period_);
        anchor_ = arrival;
        count_ = 0;
      }
    }
    int64_t t = period_ > 0 ? base_ + static_cast<int64_t>(estimate_) : arrival;
    if (t <= last_ && last_ - t < 50000000) t = last_ + 1000;
    return last_ = t;
  }

 private:
  void restart(int64_t arrival) {
    anchor_ = arrival;
    count_ = 0;
    period_ = estimate_ = 0;
  }
  int64_t anchor_ = 0, base_ = 0, last_ = 0;
  int count_ = 0;
  double period_ = 0, estimate_ = 0;  // ns; estimate_ counts from base_
};
