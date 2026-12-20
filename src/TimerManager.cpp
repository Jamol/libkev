/* Copyright (c) 2014-2025, Fengping Bao <jamol@live.com>
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

#include "TimerManager.h"
#include "EventLoopImpl.h"
#include "utils/kmtrace.h"

#include <string.h>
#include <vector>
#include <exception>

KEV_NS_USING

KEV_NS_BEGIN

#define BITMAP_BITS_PER_ELEMENT (sizeof(tv0_bitmap_[0]) * 8)

int find_first_set(unsigned int b);
TICK_COUNT_TYPE get_tick_count_ms();
TICK_COUNT_TYPE calc_time_elapse_delta_ms(TICK_COUNT_TYPE now_tick, TICK_COUNT_TYPE& start_tick);

KEV_NS_END

//////////////////////////////////////////////////////////////////////////
// Timer::Impl
Timer::Impl::Impl(TimerManager::Ptr mgr)
: timer_mgr_(mgr)
{
    
}

Timer::Impl::~Impl()
{
    cancel();
}

bool Timer::Impl::schedule(uint32_t delay_ms, Mode mode, TimerCallback cb)
{
    auto mgr = timer_mgr_.lock();
    if(mgr) {
        return mgr->scheduleTimer(&timer_node_, delay_ms, mode, std::move(cb));
    }
    return false;
}

void Timer::Impl::cancel()
{
    auto mgr = timer_mgr_.lock();
    if(mgr) {
        mgr->cancelTimer(&timer_node_);
    }
}

//////////////////////////////////////////////////////////////////////////
// TimerManager
TimerManager::TimerManager(EventLoop::Impl* loop)
: loop_(loop)
{
    memset(&tv0_bitmap_, 0, sizeof(tv0_bitmap_));
    for (int i=0; i<TV_COUNT; ++i)
    {
        for (int j=0; j<TIMER_VECTOR_SIZE; ++j)
        {
            list_init_head(&tv_[i][j]);
        }
    }
}

TimerManager::~TimerManager()
{
    // don't call clear from dtor because all of the weak pointers are expired
    // at this point and will encounter race condition when timer is destroying.
    // clear();
}

bool TimerManager::scheduleTimer(TimerNode *timer_node, uint32_t delay_ms, Timer::Mode mode, TimerCallback cb)
{
    TICK_COUNT_TYPE now_tick = get_tick_count_ms();
    bool ret = false;
    // the callback is released after the lock is released, since its destruction
    // may destroy the timer node itself (the callback may own it)
    TimerCallback dead_cb;
    {
        std::unique_lock<std::mutex> ul(mutex_);
        if (shutdown_) {
            return false;
        }
        timer_node->cancelled_ = false;
        /*if (timer_node == running_node_ && !inSameThread()) {
            // timer is running, user may reschedule the timer in callback
            if(reschedule_node_ == timer_node) {
                reschedule_node_ = nullptr;
            }
            ul.unlock();
            running_mutex_.lock();
            if(running_node_ == timer_node) {
                running_node_ = nullptr;
            }
            running_mutex_.unlock();
            ul.lock();
            if (timer_node->cancelled_) {
                // timer is cancelled in callback
                return false;
            }
        }*/
        handlePendingTimerCancellationLocked(timer_node);
        timer_node->start_tick_ = now_tick;
        timer_node->delay_ms_ = delay_ms;
        timer_node->mode_ = mode;
        timer_node->cb_.swap(cb);
        
        ret = addTimer(timer_node, FROM_SCHEDULE);
        if (ret) {
            long diff = static_cast<long>(now_tick - last_tick_);
            long remain = last_remain_ms_;
            bool need_update = remain == -1;
            if (remain > 0 && diff >= 0) {
                uint64_t new_remain = static_cast<uint64_t>(delay_ms)
                    + static_cast<uint64_t>(diff);
                if (new_remain < static_cast<uint64_t>(remain)) {
                    last_remain_ms_ = static_cast<long>(new_remain ? new_remain : 1);
                    need_update = true;
                }
            }
            if (need_update && !inSameThread()) {
                loop_->wakeup();
            }
        } else {
            // scheduling failed, don't leave the callback in the node: the callback may
            // hold a reference back to the node, which would form a reference cycle
            dead_cb = std::move(timer_node->cb_);
        }
    }
    return ret;
}

void TimerManager::cancelTimer(TimerNode *timer_node)
{
    //if(timer_node->cancelled_) {
    //    return ;
    //}
    timer_node->cancelled_ = true;

    TimerCallback dead_cb; // hold timer cb temporarily
    {
        std::unique_lock<std::mutex> ul(mutex_);
        handleRunningTimerCancellationLocked(timer_node, ul);
        handlePendingTimerCancellationLocked(timer_node);
        dead_cb = timer_node->cancel();
    }
}

void TimerManager::clear()
{
    std::vector<TimerCallback> dead_cbs; // hold timer cb temporarily
    std::unique_lock<std::mutex> ul(mutex_);
    for (int i=0; i<TV_COUNT && timer_count_ > 0; ++i)
    {
        for (int j=0; j<TIMER_VECTOR_SIZE && timer_count_ > 0; ++j)
        {
            while(!list_empty(&tv_[i][j]))
            {
                auto *timer_node = tv_[i][j].next_;
                cancelling_node_ = timer_node;
                handleRunningTimerCancellationLocked(timer_node, ul);
                if(reschedule_node_ == timer_node) {
                    reschedule_node_ = nullptr;
                }
                if(cancelling_node_ == timer_node) {
                    if(isTimerPending(cancelling_node_)) {
                        removeTimer(cancelling_node_);
                    }
                    dead_cbs.emplace_back(cancelling_node_->cancel());
                    cancelling_node_ = nullptr;
                }
            }
        }
    }
}

void TimerManager::shutdown()
{
    {
        std::lock_guard<std::mutex> g(mutex_);
        shutdown_ = true;
    }
    clear();
}

void TimerManager::handleRunningTimerCancellationLocked(TimerNode* timer_node, std::unique_lock<std::mutex>& ul)
{
    if (running_node_ == timer_node && !inSameThread()) {
        if(reschedule_node_ == timer_node) {
            reschedule_node_ = nullptr;
        }
        ul.unlock();
        running_mutex_.lock();
        if(running_node_ == timer_node) {
            running_node_ = nullptr;
        }
        running_mutex_.unlock();
        ul.lock();
    }
}

void TimerManager::handlePendingTimerCancellationLocked(TimerNode* timer_node)
{
    if(isTimerPending(timer_node)) {
        removeTimer(timer_node);
    }
    if(reschedule_node_ == timer_node) {
        reschedule_node_ = nullptr;
    }
    if(cancelling_node_ == timer_node) {
        cancelling_node_ = nullptr;
    }
}

void TimerManager::list_init_head(TimerNode* head)
{
    head->next_ = head;
    head->prev_ = head;
}

void TimerManager::list_add_node(TimerNode* head, TimerNode* timer_node)
{
    head->prev_->next_ = timer_node;
    timer_node->prev_ = head->prev_;
    timer_node->next_ = head;
    head->prev_ = timer_node;
}

void TimerManager::list_remove_node(TimerNode* timer_node)
{
    timer_node->prev_->next_ = timer_node->next_;
    timer_node->next_->prev_ = timer_node->prev_;
    timer_node->resetNode();
}

void TimerManager::list_replace(TimerNode* old_head, TimerNode* new_head)
{
    new_head->next_ = old_head->next_;
    new_head->next_->prev_ = new_head;
    new_head->prev_ = old_head->prev_;
    new_head->prev_->next_ = new_head;
    list_init_head(old_head);
}

void TimerManager::list_combine(TimerNode* from_head, TimerNode* to_head)
{
    if(from_head->next_ == from_head) {
        return ;
    }
    to_head->prev_->next_ = from_head->next_;
    from_head->next_->prev_ = to_head->prev_;
    from_head->prev_->next_ = to_head;
    to_head->prev_ = from_head->prev_;
    list_init_head(from_head);
}

bool TimerManager::list_empty(TimerNode* head)
{
    return head->next_ == head;
}

void TimerManager::set_tv0_bitmap(int idx)
{
    unsigned char a = (unsigned char)(idx/BITMAP_BITS_PER_ELEMENT);
    unsigned char b = (unsigned char)(idx%BITMAP_BITS_PER_ELEMENT);
    tv0_bitmap_[a] |= 1u << b;
}

void TimerManager::clear_tv0_bitmap(int idx)
{
    unsigned char a = (unsigned char)(idx/BITMAP_BITS_PER_ELEMENT);
    unsigned char b = (unsigned char)(idx%BITMAP_BITS_PER_ELEMENT);
    tv0_bitmap_[a] &= ~(1u << b);
}

int TimerManager::find_first_set_in_bitmap(int idx)
{
    const int bits_per_elem = static_cast<int>(BITMAP_BITS_PER_ELEMENT);
    unsigned char a = (unsigned char)(idx/BITMAP_BITS_PER_ELEMENT);
    unsigned char b = (unsigned char)(idx%BITMAP_BITS_PER_ELEMENT);
    int pos = find_first_set(tv0_bitmap_[a] >> b);
    if(-1 == pos) {
        for (int i = (a + 1) & 7; i != a; ++i, i &= 7) {
            pos = find_first_set(tv0_bitmap_[i]);
            if(-1 == pos) {
                continue;
            }
            if(i < a) {
                i += 8;
            }
            pos += (i - a - 1) * bits_per_elem;
            pos += bits_per_elem - b;
            break;
        }
    }
    if(-1 == pos && b > 0) {
        unsigned int bits = (tv0_bitmap_[a] << (bits_per_elem - b)) >> (bits_per_elem - b);
        pos = find_first_set(bits);
        if(pos >= 0) {
            pos += TIMER_VECTOR_SIZE - b;
        }
    }
    return pos;
}

int TimerManager::calcRemainLocked(TICK_COUNT_TYPE cur_tick)
{
    constexpr int scan_buckets = 5;
    int tv0_remain = find_first_set_in_bitmap(cur_tick & TIMER_VECTOR_MASK);
    const bool tv0_empty = (-1 == tv0_remain);
    if (tv0_empty) {
        tv0_remain = TIMER_VECTOR_SIZE;
    }
    // Timers in tv1 are cascaded at each 256ms window boundary: the boundary
    // at to_boundary cascades tv_[1][((cur_tick >> 8) + 1) & MASK], and each
    // following bucket is cascaded 256ms later. Wake up at the first boundary
    // that has a bucket to cascade, so cascadeTimer() moves those timers down
    // to tv0 in time. Empty buckets can be skipped, which lets poll sleep for
    // more than 256ms; scanning 5 buckets is enough for a >1s wait without
    // walking the whole vector on every loop.
    int to_boundary = TIMER_VECTOR_SIZE - static_cast<int>(cur_tick & TIMER_VECTOR_MASK);
    int next_bucket = static_cast<int>(((cur_tick >> TIMER_VECTOR_BITS) + 1) & TIMER_VECTOR_MASK);
    int wait = to_boundary + scan_buckets * TIMER_VECTOR_SIZE;
    for (int k = 0; k < scan_buckets; ++k) {
        if (!list_empty(&tv_[1][(next_bucket + k) & TIMER_VECTOR_MASK])) {
            wait = to_boundary + k * TIMER_VECTOR_SIZE;
            break;
        }
    }
    // tv2 is cascaded only when INDEX(0) wraps to 0, i.e. at a tick whose low
    // 2*TIMER_VECTOR_BITS bits are zero (every 65536ms). Sleeping across that
    // boundary would postpone moving tv2 timers down to tv1, so they stay
    // invisible to the bucket scan above and may fire late. Only wake up at
    // that boundary when its cascade bucket actually has timers.
    constexpr int tv2_period_bits = 2 * TIMER_VECTOR_BITS;
    TICK_COUNT_TYPE tv2_boundary = ((cur_tick >> tv2_period_bits) + 1) << tv2_period_bits;
    int tv2_first_bucket = static_cast<int>((tv2_boundary >> tv2_period_bits) & TIMER_VECTOR_MASK);
    if (!list_empty(&tv_[2][tv2_first_bucket])) {
        int to_tv2_cascade = static_cast<int>(tv2_boundary - cur_tick);
        if (to_tv2_cascade < wait) {
            wait = to_tv2_cascade;
        }
    }
    if (tv0_empty) {
        return wait;
    }
    return wait < tv0_remain ? wait : tv0_remain;
}

bool TimerManager::addTimer(TimerNode* timer_node, FROM from)
{
    if(0 == timer_count_ && FROM_SCHEDULE == from) {
        last_tick_ = timer_node->start_tick_;
    }
    TICK_COUNT_TYPE fire_tick = timer_node->delay_ms_ + timer_node->start_tick_;
    if(fire_tick - last_tick_ > (((TICK_COUNT_TYPE)-1)>>1)) // time backward
    {// fire it right now
        fire_tick = last_tick_;
    }
    if(fire_tick == last_tick_) {
        ++fire_tick; // = next_jiffies
    }
    TICK_COUNT_TYPE elapse_jiffies = fire_tick - last_tick_;
    TICK_COUNT_TYPE fire_jiffies = fire_tick;
    TimerNode* head;
    if(elapse_jiffies < TIMER_VECTOR_SIZE) {
        int i = fire_jiffies & TIMER_VECTOR_MASK;
        head = &tv_[0][i];
        set_tv0_bitmap(i);
        timer_node->tv_index_ = 0;
        timer_node->tl_index_ = i;
    }
    else if(elapse_jiffies < 1 << (2*TIMER_VECTOR_BITS)) {
        int i = (fire_jiffies>>TIMER_VECTOR_BITS) & TIMER_VECTOR_MASK;
        head = &tv_[1][i];
        timer_node->tv_index_ = 1;
        timer_node->tl_index_ = i;
    }
    else if(elapse_jiffies < 1 << (3*TIMER_VECTOR_BITS)) {
        int i = (fire_jiffies>>(2*TIMER_VECTOR_BITS)) & TIMER_VECTOR_MASK;
        head = &tv_[2][i];
        timer_node->tv_index_ = 2;
        timer_node->tl_index_ = i;
    }
    else if(elapse_jiffies <= 0xFFFFFFFF) {
        int i = (fire_jiffies>>(3*TIMER_VECTOR_BITS)) & TIMER_VECTOR_MASK;
        head = &tv_[3][i];
        timer_node->tv_index_ = 3;
        timer_node->tl_index_ = i;
    }
    else
    {// don't support elapse larger than 0xffffffff
        //printf("add_timer, failed, elapse=%lu, start_tick=%lu, last_tick=%lu\n", timer_node->elapse, timer_node->start_tick, last_tick_);
        KLOGE("TimerManager addTimer failed, this=" << this
            << ", node=" << timer_node
            << ", from=" << from
            << ", elapse=" << elapse_jiffies
            << ", delay=" << timer_node->delay_ms_
            << ", start_tick=" << timer_node->start_tick_
            << ", last_tick=" << last_tick_
            << ", count=" << timer_count_);
        return false;
    }
    list_add_node(head, timer_node);
    if(FROM_SCHEDULE == from || FROM_RESCHEDULE == from) {
        ++timer_count_;
    }
    return true;
}

void TimerManager::removeTimer(TimerNode* timer_node)
{
    if(0 == timer_node->tv_index_
       && timer_node->next_ != timer_node
       && timer_node->next_ == timer_node->prev_
       && timer_node->next_ == &tv_[0][timer_node->tl_index_]) {
        clear_tv0_bitmap(timer_node->tl_index_);
    }
    list_remove_node(timer_node);
    if(--timer_count_ == 0) {
        last_remain_ms_ = -1;
    }
}

int TimerManager::cascadeTimer(int tv_idx, int tl_idx)
{
    TimerNode tmp_head;
    list_init_head(&tmp_head);
    list_replace(&tv_[tv_idx][tl_idx], &tmp_head);
    TimerNode* next_node = tmp_head.next_;
    TimerNode* tmp_node = nullptr;
    while(next_node != &tmp_head)
    {
        tmp_node = next_node;
        next_node = next_node->next_;
        tmp_node->resetNode();
        if (!addTimer(tmp_node, FROM_CASCADE)) {
            KLOGE("TimerManager cascade failed, this=" << this
                << ", node=" << tmp_node
                << ", tv_idx=" << tv_idx
                << ", tl_idx=" << tl_idx
                << ", delay=" << tmp_node->delay_ms_
                << ", start_tick=" << tmp_node->start_tick_
                << ", last_tick=" << last_tick_
                << ", count=" << timer_count_);
            if (--timer_count_ == 0) {
                last_remain_ms_ = -1;
            }
        }
    }

    return tl_idx;
}

#define JIFFIES_COMPARE(j1, j2) std::make_signed<TICK_COUNT_TYPE>::type(j1 - j2)
#define INDEX(N) ((next_jiffies >> ((N+1) * TIMER_VECTOR_BITS)) & TIMER_VECTOR_MASK)
int TimerManager::checkExpire(unsigned long* remain_ms)
{
    std::unique_lock<std::mutex> ul(mutex_);
    if(0 == timer_count_) {
        if (remain_ms) {
            *remain_ms = static_cast<unsigned long>(-1);
        }
        return 0;
    }
    TICK_COUNT_TYPE now_tick = get_tick_count_ms();
    TICK_COUNT_TYPE delta_tick = calc_time_elapse_delta_ms(now_tick, last_tick_);
    if(0 == delta_tick) {
        if(remain_ms) {
            long remain = last_remain_ms_;
            if(remain != -1 && remain != 0) {
                *remain_ms = static_cast<unsigned long>(remain);
            } else {
                // calc remain time in ms
                *remain_ms = static_cast<unsigned long>(calcRemainLocked(now_tick));
                last_remain_ms_ = static_cast<long>(*remain_ms);
            }
        }
        return 0;
    }
    TICK_COUNT_TYPE cur_jiffies = now_tick;
    TICK_COUNT_TYPE next_jiffies = last_tick_+1;
    last_tick_ = now_tick;
    TICK_COUNT_TYPE last_tick = now_tick;
    TimerNode tmp_head;
    list_init_head(&tmp_head);
    std::vector<TimerCallback> timer_cbs; // hold timer cb temporarily
    while(JIFFIES_COMPARE(cur_jiffies, next_jiffies) >= 0)
    {
        int idx = next_jiffies & TIMER_VECTOR_MASK;
#if 1
        int delta = 0;
        if(0 != idx && (delta = find_first_set_in_bitmap(idx)) != 0) {
            if(-1 == delta || ((idx + delta)&TIMER_VECTOR_MASK) < idx) { // run over 0
                delta = TIMER_VECTOR_SIZE-idx; // need cascade timer when index 0
            }
            idx += delta;
            idx &= TIMER_VECTOR_MASK;
            next_jiffies += delta;
            if(JIFFIES_COMPARE(next_jiffies, cur_jiffies) > 0) {
                next_jiffies = cur_jiffies + 1;
                break;
            }
        }
#endif
        ++next_jiffies;
        if (!idx &&
            !cascadeTimer(1, INDEX(0)) &&
            !cascadeTimer(2, INDEX(1))) {
            cascadeTimer(3, INDEX(2));
        }
        list_combine(&tv_[0][idx], &tmp_head);
        clear_tv0_bitmap(idx);
    }

    int count = 0;
    while(!list_empty(&tmp_head))
    {
        reschedule_node_ = tmp_head.next_;
        running_node_ = reschedule_node_;
        list_remove_node(reschedule_node_);
        --timer_count_;
        TimerCallback timer_cb;
        timer_cb.swap(reschedule_node_->cb_);
        ul.unlock(); // sync nodes in tmp_list with cancel_timer.

        {
            std::lock_guard<std::mutex> rg(running_mutex_);
            if (running_node_) {
                //(*running_node_)();
                if (!running_node_->cancelled_ && timer_cb) {
                    try {
                        timer_cb();
                    } catch (const std::exception &e) {
                        KLOGE("checkExpire, timer callback threw an exception: " << e.what());
                    } catch (...) {
                        KLOGE("checkExpire, timer callback threw an unknown exception");
                    }
                }
                running_node_ = nullptr;
                ++count;
            }
        }
        
        ul.lock();
        if(reschedule_node_) {
            if (!shutdown_ && reschedule_node_->mode_ == Timer::Mode::REPEATING && !reschedule_node_->cancelled_) {
                const auto delay_ms = reschedule_node_->delay_ms_;
                if (delay_ms > 0) {
                    auto expected_tick = reschedule_node_->start_tick_ + delay_ms;
                    int64_t diff_ms = static_cast<int64_t>(now_tick - expected_tick);
                    if (diff_ms >= static_cast<int64_t>(delay_ms)) {
                        // the loop was blocked for a while, skip the missed rounds
                        int64_t rounds = diff_ms / static_cast<int64_t>(delay_ms);
                        expected_tick += delay_ms * static_cast<TICK_COUNT_TYPE>(rounds);
                    }
                    reschedule_node_->start_tick_ = expected_tick;
                } else {
                    reschedule_node_->start_tick_ = now_tick;
                }
                timer_cb.swap(reschedule_node_->cb_);
                addTimer(reschedule_node_, FROM_RESCHEDULE);
            } else {
                //timer_cbs.emplace_back(reschedule_node_->cancel());
                if (timer_cb) {
                    timer_cbs.emplace_back(std::move(timer_cb));
                }
            }
            reschedule_node_ = nullptr;
        } else {
            if (timer_cb) {
                timer_cbs.emplace_back(std::move(timer_cb));
            }
        }
    }

    if(remain_ms) {
        if (0 == timer_count_) {
            *remain_ms = static_cast<unsigned long>(-1);
            last_remain_ms_ = -1;
        } else {
            // calc remain time in ms
            *remain_ms = static_cast<unsigned long>(calcRemainLocked(cur_jiffies));
            // last_remain_ms_ is the wait time based on last_tick_, so
            // last_tick_ + last_remain_ms_ is the absolute wakeup tick.
            // Cache it before *remain_ms is adjusted by delta_tick below,
            // keeping the same base as scheduleTimer's delay_ms + diff.
            last_remain_ms_ = static_cast<long>(*remain_ms);
            now_tick = get_tick_count_ms();
            delta_tick = calc_time_elapse_delta_ms(now_tick, last_tick);
            if(*remain_ms <= delta_tick) {
                *remain_ms = 0;
            } else {
                *remain_ms -= (unsigned long)delta_tick;
            }
        }
    }
    // timer_cbs is declared after ul, so it is destroyed before ul. Without
    // this explicit unlock, the callbacks (which may own timer nodes or call
    // back into TimerManager) would be released while mutex_ is still held.
    ul.unlock();
    return count;
}
