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
#include <aist_utility/butterworth_lpf.hpp>
#include <aist_filters/filter_traits.hpp>

namespace aist_filters
{
template <class T>
class ButterworthFilter : public filters::FilterBase<T>
{
  private:
    using super    = filters::FilterBase<T>;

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
};

template <class T> bool
ButterworthFilter<T>::configure()
{
    double      sampling_frequency, cutoff_frequency;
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

    lpf_ = std::make_unique<lpf_t>(half_order,
                                   cutoff_frequency/sampling_frequency);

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

    storage_t   storage_in;
    traits_t::assign(storage_in, data_in);
    traits_t::assign(data_out, lpf_->filter(storage_in));

    return true;
}

}  // namespace aist_filters
