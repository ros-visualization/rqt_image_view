/*
 * Copyright (c) 2026, Open Source Robotics Foundation, Inc.
 * Copyright (c) 2011, Dirk Thomas, TU Darmstadt
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the TU Darmstadt nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef RQT_IMAGE_VIEW__DETAIL__TOPIC_NAME_HPP_
#define RQT_IMAGE_VIEW__DETAIL__TOPIC_NAME_HPP_

#include <QList>  // NOLINT
#include <QString>  // NOLINT

namespace rqt_image_view
{
namespace detail
{

// Convert a topic name as shown in the topic list to the value stored in the
// list item, which separates the transport with a space.
//
// For example "/camera/image/compressed" becomes "/camera/image compressed"
// when "compressed" is one of `transports`. Other names are returned as is.
//
// @param topic       Topic name, for example from the command line or the
//                    saved settings.
// @param transports  Names of the declared transports, without the
//                    "image_transport/" prefix.
[[nodiscard]] QString topicToItemData(const QString & topic, const QList<QString> & transports);

}  // namespace detail
}  // namespace rqt_image_view

#endif  // RQT_IMAGE_VIEW__DETAIL__TOPIC_NAME_HPP_
