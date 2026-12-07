// Software License Agreement (BSD License)
//
// Copyright (c) 2021, National Institute of Advanced Industrial Science and Technology (AIST)
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
//  * Neither the name of National Institute of Advanced Industrial
//    Science and Technology (AIST) nor the names of its contributors
//    may be used to endorse or promote products derived from this software
//    without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Author: Toshio Ueshiba
//
#pragma once

#include <filters/filter_base.hpp>
#include <aist_filters/filter_traits.hpp>
#include <aist_utility/butterworth_lpf.hpp>

namespace aist_filters
{
template <class T>
class ButterworthFilter : public filters::FilterBase<T>
{
  private:
    using super = filters::FilterBase<T>;

    template <class T_>
    static T_      _element(T_)                                         ;
    template <class T_>
    static T_      _element(std::vector<T_>)                            ;
    static double  _element(geometry_msgs::msg::WrenchStamped)          ;

    using element_t = decltype(_element(std::declval<T>()));
    using traits_t  = FilterTraits<T>;
    using storage_t = typename traits_t::StorageType;
    using lpf_t     = aist_utility::ButterworthLPF<element_t, storage_t>;

  public:
    bool        configure()                                     override;
    bool        update(const T& data_in, T& data_out)           override;

  private:
    std::unique_ptr<lpf_t>      lpf_;
    storage_t                   x_;     // internal storage for previous output
};

template <class T> bool
ButterworthFilter<T>::configure()
{
    int         sampling_frequency, cutoff_frequency;
    size_t      half_order;

    if (!super::getParam("sampling_frequency", sampling_frequency))
    {
        RCLCPP_ERROR(super::logging_interface_->get_logger(),
                     "ButterworthFilter did not find param sampling_frequency");
        return false;
    }
    if (!super::getParam("cutoff_frequency", cutoff_frequency))
    {
        RCLCPP_ERROR(super::logging_interface_->get_logger(),
                     "ButterworthFilter did not find param cutoff_frequency");
        return false;
    }
    if (!super::getParam("half_order", half_order))
    {
        RCLCPP_ERROR(super::logging_interface_->get_logger(),
                     "ButterworthFilter did not find param half_order");
        return false;
    }
    RCLCPP_INFO(super::logging_interface_->get_logger(),
                "sampling_frequency=%d, cutoff_frequency=%d, half_order=%ld",
                sampling_frequency, cutoff_frequency, half_order);

  // Create a filter instance.
    lpf_ = std::make_unique<lpf_t>(half_order,
                                   element_t(cutoff_frequency)/
                                   element_t(sampling_frequency));

  // Set NaN to the internal storage, which means no values are yet output.
    traits_t::initialize(x_);

    return true;
}

template <class T> bool
ButterworthFilter<T>::update(const T& data_in, T& data_out)
{
    if (!super::configured_ || !lpf_)
    {
        RCLCPP_ERROR(super::logging_interface_->get_logger(),
                     "Filter is not configured");
        return false;
    }

  // Check if any values have been output in the past.
    if (traits_t::is_nan(x_) || traits_t::is_empty(x_))
    {
        if (!traits_t::is_finite(data_in))
            return false;

        traits_t::assign(x_, data_in);  // Copy the input to internal storage
        lpf_->reset(x_);                // Reset internal state of the filter
    }
    else
    {
        traits_t::validate_input(data_in, x_, data_out);
        traits_t::assign(x_, data_in);  // Copy the input to internal storage
    }

    lpf_->filter(x_);                   // Apply filter to the internal storage
    traits_t::assign(data_out, x_);     // Copy back internal storage to output

    return true;
}
}  // namespace aist_filters
