#pragma once
#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace common_utils {
// Controls waits only. The caller still performs every original fixed physics step.
class PhysicsCadence {
public:
    explicit PhysicsCadence(uint64_t period, unsigned max_skipped_waits=32)
        : period_(period),limit_(max_skipped_waits) {
        if(!period || !limit_ || limit_>32 || period>std::numeric_limits<uint64_t>::max()/32)
            throw std::invalid_argument("Invalid bounded physics cadence");
    }
    uint64_t delay_after(uint64_t start,uint64_t end,bool active) {
        const bool regressed=end<start || (initialized_ && start<last_end_);
        if(!active || regressed) {
            initialized_=false;skipped_=0;
            return end>=start && end-start<period_ ? period_-(end-start) : period_;
        }
        next_due_=initialized_ ? add(next_due_,period_) : add(start,period_);
        initialized_=true;last_end_=end;
        if(end<next_due_) {skipped_=0;return std::min(period_,next_due_-end);}
        const uint64_t max_debt=period_*limit_;
        if(end-next_due_>max_debt)next_due_=end-max_debt;
        if(skipped_<limit_) {++skipped_;return 0;}
        // Bound bursts even under sustained overload. Discard wait debt, not physics steps.
        initialized_=false;skipped_=0;
        return period_;
    }
private:
    static uint64_t add(uint64_t a,uint64_t b) {
        return b>std::numeric_limits<uint64_t>::max()-a ? std::numeric_limits<uint64_t>::max() : a+b;
    }
    uint64_t period_,next_due_=0,last_end_=0;
    unsigned limit_,skipped_=0;
    bool initialized_=false;
};
}
