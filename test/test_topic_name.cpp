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

#include <gtest/gtest.h>

#include <rqt_image_view/detail/topic_name.hpp>

using rqt_image_view::detail::topicToItemData;

static const QList<QString> kTransports = {"raw", "compressed", "theora"};

TEST(TopicToItemData, TransportTopicIsSplit)
{
  EXPECT_EQ(QString("/camera/image compressed"),
    topicToItemData("/camera/image/compressed", kTransports));
  EXPECT_EQ(QString("/image theora"), topicToItemData("/image/theora", kTransports));
}

TEST(TopicToItemData, RawTopicIsUnchanged)
{
  EXPECT_EQ(QString("/camera/image"), topicToItemData("/camera/image", kTransports));
  EXPECT_EQ(QString("/camera/image/raw"), topicToItemData("/camera/image/raw", kTransports));
}

TEST(TopicToItemData, UnknownTransportIsUnchanged)
{
  EXPECT_EQ(QString("/camera/image/zstd"), topicToItemData("/camera/image/zstd", kTransports));
}

TEST(TopicToItemData, TopicWithoutBaseIsUnchanged)
{
  EXPECT_EQ(QString("/compressed"), topicToItemData("/compressed", kTransports));
  EXPECT_EQ(QString("compressed"), topicToItemData("compressed", kTransports));
  EXPECT_EQ(QString(""), topicToItemData("", kTransports));
}

TEST(TopicToItemData, ItemDataIsUnchanged)
{
  EXPECT_EQ(QString("/camera/image compressed"),
    topicToItemData("/camera/image compressed", kTransports));
}
