//
//  defer.h
//  kev
//
//  Created by Fengping Bao <jamol@live.com> on 9/9/15.
//  Copyright © 2015 kev. All rights reserved.
//

#pragma once

#include <utility>
#include <type_traits>

namespace kev {

namespace detail {
template<class T, class = void>
struct is_noargs_invocable : std::false_type {};
template<class T>
struct is_noargs_invocable<T, decltype(void(std::declval<T&>()()))> : std::true_type {};
}

template<class Callable>
class DeferExec final
{
    static_assert(detail::is_noargs_invocable<Callable>::value,
        "DeferExec<Callable> Callable must be invocable with no arguments, e.g. []{ ... }");
public:
    DeferExec(Callable c) : c_(std::move(c)) {}
    DeferExec(DeferExec &&other) : c_(std::move(other.c_)), valid_(other.valid_) { other.valid_ = false; }
    ~DeferExec() { if (valid_) c_(); }
    
    DeferExec(const DeferExec &) = delete;
    DeferExec& operator=(const DeferExec &) = delete;
private:
    Callable c_;
    bool valid_{ true };
};

template <typename Callable>
DeferExec<Callable> make_defer(Callable c) {
    static_assert(detail::is_noargs_invocable<Callable>::value,
        "make_defer: argument must be invocable with no arguments, e.g. []{ ... }");
    return {std::move(c)};
}

} // namespace kev

#define CONCAT_XY(x, y) x##y
#define MAKE_DEFER(r, l) auto CONCAT_XY(defer_exec_, l) = kev::make_defer([&] () { r; })
#define DEFER(r) MAKE_DEFER(r, __LINE__)
