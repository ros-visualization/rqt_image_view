/*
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


#include <algorithm>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rqt_image_view/detail/pixel_format.hpp>
#include <rqt_image_view/detail/pixel_mapping.hpp>
#include <rqt_image_view/image_view.hpp>
#include <rqt_image_view/linear_to_srgb.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <QFileDialog>  // NOLINT
#include <QFont>  // NOLINT
#include <QFontDatabase>  // NOLINT
#include <QMessageBox>  // NOLINT
#include <QPainter>  // NOLINT
#include <QPoint>  // NOLINT
#include <QRegularExpressionValidator>  // NOLINT
#include <QTimer>  // NOLINT

namespace rqt_image_view
{

static const std::map<std::string, int> COLOR_SCHEME_MAP
{
  {"Gray", -1},  // Special case: no color map
  {"Autumn", cv::COLORMAP_AUTUMN},
  {"Bone", cv::COLORMAP_BONE},
  {"Cool", cv::COLORMAP_COOL},
  {"Hot", cv::COLORMAP_HOT},
  {"Hsv", cv::COLORMAP_HSV},
  {"Jet", cv::COLORMAP_JET},
  {"Ocean", cv::COLORMAP_OCEAN},
  {"Pink", cv::COLORMAP_PINK},
  {"Rainbow", cv::COLORMAP_RAINBOW},
  {"Spring", cv::COLORMAP_SPRING},
  {"Summer", cv::COLORMAP_SUMMER},
  {"Winter", cv::COLORMAP_WINTER}
};  // following OpenCV options https://docs.opencv.org/4.x/d3/d50/group__imgproc__colormap.html

namespace
{
constexpr int INFO_BAR_UPDATE_INTERVAL_MS = 500;
// Coalescing interval for the hover label; see hover_throttle_timer_.
constexpr int HOVER_THROTTLE_INTERVAL_MS = 30;

// Right-pad to this width so the framerate field doesn't shift neighbours.
constexpr int FRAMERATE_FIELD_WIDTH = 4;
constexpr const char * FRAMERATE_SIZING_SAMPLE = "99.9 Hz";
constexpr double SUB_HERTZ_FLOOR = 0.05;

// NBSP as fill so HTML rendering doesn't collapse the alignment padding.
constexpr QChar NBSP(0x00A0);
}  // namespace

ImageView::ImageView()
: rqt_gui_cpp::Plugin()
  , widget_(0)
  , num_gridlines_(0)
  , rotate_state_(ROTATE_0)
  , latest_rotation_degrees_(0)
  , info_bar_stats_timer_(nullptr)
  , hover_throttle_timer_(nullptr)
{
  setObjectName("ImageView");
}

void ImageView::initPlugin(qt_gui_cpp::PluginContext & context)
{
  widget_ = new QWidget();
  ui_.setupUi(widget_);

  if (context.serialNumber() > 1) {
    widget_->setWindowTitle(widget_->windowTitle() + " (" +
        QString::number(context.serialNumber()) + ")");
  }
  context.addWidget(widget_);

  // set the color scheme list in the UI
  for (const auto & kv : COLOR_SCHEME_MAP) {
    ui_.color_scheme_combo_box->addItem(QString::fromStdString(kv.first), QVariant(kv.second));
  }

  // set default color scheme to Gray
  ui_.color_scheme_combo_box->setCurrentIndex(ui_.color_scheme_combo_box->findText("Gray"));
  ui_.color_scheme_combo_box->setCurrentText("Gray");

  updateTopicList();
  ui_.topics_combo_box->setCurrentIndex(ui_.topics_combo_box->findText(""));
  connect(ui_.topics_combo_box, SIGNAL(currentIndexChanged(int)), this, SLOT(onTopicChanged(int)));

  ui_.refresh_topics_push_button->setIcon(QIcon::fromTheme("view-refresh"));
  connect(ui_.refresh_topics_push_button, SIGNAL(pressed()), this, SLOT(updateTopicList()));

  ui_.zoom_1_push_button->setIcon(QIcon::fromTheme("zoom-original"));
  connect(ui_.zoom_1_push_button, SIGNAL(toggled(bool)), this, SLOT(onZoom1(bool)));

  connect(ui_.dynamic_range_check_box, SIGNAL(toggled(bool)), this, SLOT(onDynamicRange(bool)));

  ui_.save_as_image_push_button->setIcon(QIcon::fromTheme("document-save-as"));
  connect(ui_.save_as_image_push_button, SIGNAL(pressed()), this, SLOT(saveImage()));

  connect(ui_.num_gridlines_spin_box, SIGNAL(valueChanged(int)), this, SLOT(updateNumGridlines()));

  // set topic name if passed in as argument
  const QStringList & argv = context.argv();
  if (!argv.empty()) {
    arg_topic_name = argv[0];
    selectTopic(arg_topic_name);
  }
  pub_topic_custom_ = false;

  ui_.image_frame->setOuterLayout(ui_.image_layout);

  // see http://www.ros.org/wiki/ROS/Concepts#Names.Valid_Names (but also accept an empty field)
  QRegularExpression  rx("([a-zA-Z/][a-zA-Z0-9_/]*)?");
  ui_.publish_click_location_topic_line_edit->setValidator(new QRegularExpressionValidator(rx,
      this));
  connect(ui_.publish_click_location_check_box, SIGNAL(toggled(bool)), this,
      SLOT(onMousePublish(bool)));
  connect(ui_.image_frame, SIGNAL(mouseLeft(int,int)), this, SLOT(onMouseLeft(int,int)));  // NOLINT
  connect(ui_.publish_click_location_topic_line_edit, SIGNAL(editingFinished()), this,
      SLOT(onPubTopicChanged()));

  connect(ui_.smooth_image_check_box, SIGNAL(toggled(bool)), ui_.image_frame,
      SLOT(onSmoothImageChanged(bool)));

  connect(ui_.rotate_left_push_button, SIGNAL(clicked(bool)), this, SLOT(onRotateLeft()));
  connect(ui_.rotate_right_push_button, SIGNAL(clicked(bool)), this, SLOT(onRotateRight()));

  // Make sure we have enough space for "XXX °"
  // QFontMetrics::width(QChar) is deprecated starting from qt version 5.11.0
  // https://doc.qt.io/qt-5/qfontmetrics.html#horizontalAdvance-1
  ui_.rotate_label->setMinimumWidth(
    ui_.rotate_label->fontMetrics().horizontalAdvance("XXX°")
  );

  hide_toolbar_action_ = new QAction(tr("Hide toolbar"), this);
  hide_toolbar_action_->setCheckable(true);
  ui_.image_frame->addAction(hide_toolbar_action_);
  connect(hide_toolbar_action_, SIGNAL(toggled(bool)), this, SLOT(onHideToolbarChanged(bool)));

  setupInfoBar();
}

void ImageView::setupInfoBar()
{
  ui_.info_bar_toggle_button->setIcon(QIcon::fromTheme("dialog-information"));
  ui_.resolution_label->setTextFormat(Qt::PlainText);
  ui_.encoding_label->setTextFormat(Qt::PlainText);
  ui_.framerate_label->setTextFormat(Qt::PlainText);
  ui_.hover_label->setTextFormat(Qt::RichText);
  // Use the platform's fixed-pitch font for the whole info bar so that the
  // padded numbers (framerate, hover coords, channel values) stay column-
  // aligned and do not shift neighbours as values change magnitude.
  ui_.info_bar_widget->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  ui_.framerate_label->setMinimumWidth(
    ui_.framerate_label->fontMetrics().horizontalAdvance(FRAMERATE_SIZING_SAMPLE)
  );
  connect(ui_.info_bar_toggle_button, SIGNAL(toggled(bool)), this,
      SLOT(onInfoBarToggled(bool)));
  connect(ui_.image_frame, SIGNAL(mouseMovedOnImage(int,int)), this,  // NOLINT
      SLOT(onMouseMovedOnImage(int,int)));  // NOLINT
  connect(ui_.image_frame, SIGNAL(mouseExitedImage()), this, SLOT(onMouseExitedImage()));

  info_bar_stats_timer_ = new QTimer(this);
  info_bar_stats_timer_->setInterval(INFO_BAR_UPDATE_INTERVAL_MS);
  connect(info_bar_stats_timer_, SIGNAL(timeout()), this, SLOT(updateInfoBarStats()));

  hover_throttle_timer_ = new QTimer(this);
  hover_throttle_timer_->setInterval(HOVER_THROTTLE_INTERVAL_MS);
  hover_throttle_timer_->setSingleShot(true);
  connect(hover_throttle_timer_, SIGNAL(timeout()), this, SLOT(flushHoverLabel()));
}

void ImageView::shutdownPlugin()
{
  subscriber_.shutdown();
  pub_mouse_left_.reset();
}

void ImageView::saveSettings(
  qt_gui_cpp::Settings & plugin_settings,
  qt_gui_cpp::Settings & instance_settings) const
{
  (void)plugin_settings;
  QString topic = ui_.topics_combo_box->currentText();
  // qDebug("ImageView::saveSettings() topic '%s'", topic.toStdString().c_str());
  instance_settings.setValue("topic", topic);
  instance_settings.setValue("zoom1", ui_.zoom_1_push_button->isChecked());
  instance_settings.setValue("dynamic_range", ui_.dynamic_range_check_box->isChecked());
  instance_settings.setValue("max_range", ui_.max_range_double_spin_box->value());
  instance_settings.setValue("publish_click_location",
      ui_.publish_click_location_check_box->isChecked());
  instance_settings.setValue("mouse_pub_topic", ui_.publish_click_location_topic_line_edit->text());
  instance_settings.setValue("toolbar_hidden", hide_toolbar_action_->isChecked());
  instance_settings.setValue("num_gridlines", ui_.num_gridlines_spin_box->value());
  instance_settings.setValue("smooth_image", ui_.smooth_image_check_box->isChecked());
  instance_settings.setValue("linear_input", ui_.linear_input_check_box->isChecked());
  instance_settings.setValue("rotate", rotate_state_.load(std::memory_order_relaxed));
  instance_settings.setValue("color_scheme", ui_.color_scheme_combo_box->currentIndex());
  instance_settings.setValue("show_info_bar", ui_.info_bar_toggle_button->isChecked());
}

void ImageView::restoreSettings(
  const qt_gui_cpp::Settings & plugin_settings,
  const qt_gui_cpp::Settings & instance_settings)
{
  (void)plugin_settings;
  bool zoom1_checked = instance_settings.value("zoom1", false).toBool();
  ui_.zoom_1_push_button->setChecked(zoom1_checked);

  bool dynamic_range_checked = instance_settings.value("dynamic_range", false).toBool();
  ui_.dynamic_range_check_box->setChecked(dynamic_range_checked);

  double max_range = instance_settings.value("max_range",
      ui_.max_range_double_spin_box->value()).toDouble();
  ui_.max_range_double_spin_box->setValue(max_range);

  num_gridlines_ = instance_settings.value("num_gridlines",
      ui_.num_gridlines_spin_box->value()).toInt();
  ui_.num_gridlines_spin_box->setValue(num_gridlines_);

  QString topic = instance_settings.value("topic", "").toString();
  // don't overwrite topic name passed as command line argument
  if (!arg_topic_name.isEmpty()) {
    arg_topic_name = "";
  } else {
    // qDebug("ImageView::restoreSettings() topic '%s'", topic.toStdString().c_str());
    selectTopic(topic);
  }

  bool publish_click_location = instance_settings.value("publish_click_location", false).toBool();
  ui_.publish_click_location_check_box->setChecked(publish_click_location);

  QString pub_topic = instance_settings.value("mouse_pub_topic", "").toString();
  ui_.publish_click_location_topic_line_edit->setText(pub_topic);

  bool toolbar_hidden = instance_settings.value("toolbar_hidden", false).toBool();
  hide_toolbar_action_->setChecked(toolbar_hidden);

  bool smooth_image_checked = instance_settings.value("smooth_image", false).toBool();
  ui_.smooth_image_check_box->setChecked(smooth_image_checked);

  bool linear_input_checked = instance_settings.value("linear_input", false).toBool();
  ui_.linear_input_check_box->setChecked(linear_input_checked);

  {
    auto restored = static_cast<RotateState>(instance_settings.value("rotate", 0).toInt());
    if (restored >= ROTATE_STATE_COUNT) {
      restored = ROTATE_0;
    }
    rotate_state_.store(restored, std::memory_order_relaxed);
  }
  syncRotateLabel();

  // set default color scheme to Gray
  ui_.color_scheme_combo_box->setCurrentIndex(ui_.color_scheme_combo_box->findText("Gray"));
  ui_.color_scheme_combo_box->setCurrentText("Gray");

  const bool show_info_bar = instance_settings.value("show_info_bar", false).toBool();
  ui_.info_bar_toggle_button->setChecked(show_info_bar);
  // setChecked() is silent when state matches the .ui default; sync explicitly.
  onInfoBarToggled(show_info_bar);
}

void ImageView::updateTopicList()
{
  QSet<QString> message_types;
  message_types.insert("sensor_msgs/Image");
  message_types.insert("sensor_msgs/msg/Image");
  QSet<QString> message_sub_types;
  message_sub_types.insert("sensor_msgs/CompressedImage");
  message_sub_types.insert("sensor_msgs/msg/CompressedImage");

  // get declared transports
  QList<QString> transports;
  image_transport::ImageTransport it{*node_};
  std::vector<std::string> declared = it.getDeclaredTransports();
  for (std::vector<std::string>::const_iterator it = declared.begin(); it != declared.end(); it++) {
    // qDebug("ImageView::updateTopicList() declared transport '%s'", it->c_str());
    QString transport = it->c_str();

    // strip prefix from transport name
    QString prefix = "image_transport/";
    if (transport.startsWith(prefix)) {
      transport = transport.mid(prefix.length());
    }
    transports.append(transport);
  }

  QString selected = ui_.topics_combo_box->currentText();

  // fill combo box
  QList<QString> topics = getTopics(message_types, message_sub_types, transports).values();
  topics.append("");
  std::sort(topics.begin(), topics.end());
  ui_.topics_combo_box->clear();
  for (QList<QString>::const_iterator it = topics.begin(); it != topics.end(); it++) {
    QString label(*it);
    label.replace(" ", "/");
    ui_.topics_combo_box->addItem(label, QVariant(*it));
  }

  // restore previous selection
  selectTopic(selected);
}

namespace
{
// A topic is hidden if any '/'-separated token starts with an underscore,
// e.g. the <topic>/_buf_cpu channels created by buffer-aware rmw
// implementations.  Mirrors rclpy's topic_or_service_is_hidden(), which is
// what "ros2 topic list" uses to hide such names by default.
bool topicIsHidden(const std::string & name)
{
  size_t start = 0;
  while (start < name.size()) {
    size_t end = name.find('/', start);
    if (end == std::string::npos) {
      end = name.size();
    }
    if (end > start && name[start] == '_') {
      return true;
    }
    start = end + 1;
  }
  return false;
}
}  // namespace

QSet<QString> ImageView::getTopics(
  const QSet<QString> & message_types,
  const QSet<QString> & message_sub_types, const QList<QString> & transports)
{
  std::map<std::string, std::vector<std::string>> topic_info = node_->get_topic_names_and_types();

  QSet<QString> all_topics;
  for (std::map<std::string, std::vector<std::string>>::iterator it = topic_info.begin();
    it != topic_info.end(); ++it)
  {
    all_topics.insert(it->first.c_str());
  }

  QSet<QString> topics;
  for (std::map<std::string, std::vector<std::string>>::iterator it = topic_info.begin();
    it != topic_info.end(); ++it)
  {
    if (topicIsHidden(it->first)) {
      continue;
    }
    for (std::vector<std::string>::const_iterator msg_type_it = it->second.begin();
      msg_type_it != it->second.end(); ++msg_type_it)
    {
      if (message_types.contains(msg_type_it->c_str())) {
        QString topic = it->first.c_str();

        // add raw topic
        topics.insert(topic);
        // qDebug("ImageView::getTopics() raw topic '%s'", topic.toStdString().c_str());

        // add transport specific sub-topics
        for (QList<QString>::const_iterator jt = transports.begin(); jt != transports.end(); jt++) {
          if (all_topics.contains(topic + "/" + *jt)) {
            QString sub = topic + " " + *jt;
            topics.insert(sub);
            // qDebug("ImageView::getTopics() transport specific sub-topic '%s'",
            //   sub.toStdString().c_str());
          }
        }
      }
      if (message_sub_types.contains(msg_type_it->c_str())) {
        QString topic = it->first.c_str();
        int index = topic.lastIndexOf("/");
        if (index != -1) {
          topic.replace(index, 1, " ");
          topics.insert(topic);
          // qDebug("ImageView::getTopics() transport specific sub-topic '%s'",
          //   topic.toStdString().c_str());
        }
      }
    }
  }
  return topics;
}

void ImageView::selectTopic(const QString & topic)
{
  int index = ui_.topics_combo_box->findText(topic);
  if (index == -1) {
    // add topic name to list if not yet in
    QString label(topic);
    label.replace(" ", "/");
    ui_.topics_combo_box->addItem(label, QVariant(topic));
    index = ui_.topics_combo_box->findText(topic);
  }
  ui_.topics_combo_box->setCurrentIndex(index);
}

void ImageView::onTopicChanged(int index)
{
  conversion_mat_.release();

  // shutdown() is not a synchronous drain; an in-flight callback may briefly
  // re-seed the state we reset below, but the next assignments overwrite it.
  subscriber_.shutdown();

  {
    QMutexLocker lock(&latest_msg_mutex_);
    latest_msg_.reset();
    latest_rotation_degrees_ = 0;
  }
  {
    QMutexLocker lock(&framerate_mutex_);
    framerate_estimator_.reset();
  }
  pending_hover_.reset();
  if (hover_throttle_timer_ != nullptr) {
    hover_throttle_timer_->stop();
  }

  // reset image on topic change
  ui_.image_frame->setImage(QImage());

  // Refresh the info-bar labels immediately rather than waiting for the next
  // 500 ms tick to clear the stale resolution/encoding/framerate.
  if (ui_.info_bar_toggle_button->isChecked()) {
    updateInfoBarStats();
    clearHoverLabel();
  }

  QStringList parts = ui_.topics_combo_box->itemData(index).toString().split(" ");
  QString topic = parts.first();
  QString transport = parts.length() == 2 ? parts.last() : "raw";

  if (!topic.isEmpty()) {
    const image_transport::TransportHints hints(*node_, transport.toStdString());
    try {
      auto subscription_options = rclcpp::SubscriptionOptions();

      if (transport == "raw") {
        subscription_options.acceptable_buffer_backends = "any";
      }

      // TODO(jacobperron): Enable once ROS CLI args are supported
      // https://github.com/ros-visualization/rqt/issues/262
      // subscription_options.qos_overriding_options =
      //   rclcpp::QosOverridingOptions::with_default_policies();
      subscriber_ = image_transport::create_subscription(
        *node_,
        topic.toStdString(),
        std::bind(&ImageView::callbackImage, this, std::placeholders::_1),
        hints.getTransport(),
        rclcpp::SensorDataQoS(),
        subscription_options);
      qDebug("ImageView::onTopicChanged() to topic '%s' with transport '%s'",
          topic.toStdString().c_str(), subscriber_.getTransport().c_str());
    } catch (const std::exception & e) {
      // Broad catch: an uncaught exception out of a Qt slot is UB in Qt 6.
      RCLCPP_ERROR(
        node_->get_logger(),
        "rqt_image_view: failed to subscribe to '%s' with transport '%s': %s",
        topic.toStdString().c_str(),
        transport.toStdString().c_str(),
        e.what());
      QMessageBox::warning(widget_, tr("Loading image transport plugin failed"), e.what());
    }
  }

  onMousePublish(ui_.publish_click_location_check_box->isChecked());
}

void ImageView::onZoom1(bool checked)
{
  if (checked) {
    if (ui_.image_frame->getImage().isNull()) {
      return;
    }
    ui_.image_frame->setInnerFrameFixedSize(ui_.image_frame->getImage().size());
  } else {
    ui_.image_frame->setInnerFrameMinimumSize(QSize(80, 60));
    ui_.image_frame->setMaximumSize(QSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX));
    widget_->setMinimumSize(QSize(80, 60));
    widget_->setMaximumSize(QSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX));
  }
}

void ImageView::onDynamicRange(bool checked)
{
  ui_.max_range_double_spin_box->setEnabled(!checked);
}

void ImageView::updateNumGridlines()
{
  num_gridlines_ = ui_.num_gridlines_spin_box->value();
}

void ImageView::saveImage()
{
  // take a snapshot before asking for the filename
  QImage img = ui_.image_frame->getImageCopy();

  QString file_name = QFileDialog::getSaveFileName(widget_, tr("Save as image"), "image.png",
      tr("Image (*.bmp *.jpg *.png *.tiff)"));
  if (file_name.isEmpty()) {
    return;
  }

  img.save(file_name);
}

void ImageView::onMousePublish(bool checked)
{
  std::string topicName;
  if(pub_topic_custom_) {
    topicName = ui_.publish_click_location_topic_line_edit->text().toStdString();
  } else {
    if(!subscriber_.getTopic().empty()) {
      topicName = subscriber_.getTopic() + "_mouse_left";
    } else {
      topicName = "mouse_left";
    }
    ui_.publish_click_location_topic_line_edit->setText(QString::fromStdString(topicName));
  }

  if(checked) {
    pub_mouse_left_ = node_->create_publisher<geometry_msgs::msg::Point>(topicName, 1000);
  } else {
    pub_mouse_left_.reset();
  }
}

void ImageView::onMouseLeft(int x, int y)
{
  if(ui_.publish_click_location_check_box->isChecked() && !ui_.image_frame->getImage().isNull()) {
    geometry_msgs::msg::Point clickCanvasLocation;
    // Publish click location in pixel coordinates
    clickCanvasLocation.x = round(static_cast<double>(x) /
      static_cast<double>(ui_.image_frame->width()) *
      static_cast<double>(ui_.image_frame->getImage().width()));
    clickCanvasLocation.y = round(static_cast<double>(y) /
      static_cast<double>(ui_.image_frame->height()) *
      static_cast<double>(ui_.image_frame->getImage().height()));
    clickCanvasLocation.z = 0;

    geometry_msgs::msg::Point clickLocation = clickCanvasLocation;

    switch (rotate_state_.load(std::memory_order_relaxed)) {
      case ROTATE_90:
        clickLocation.x = clickCanvasLocation.y;
        clickLocation.y = ui_.image_frame->getImage().width() - clickCanvasLocation.x;
        break;
      case ROTATE_180:
        clickLocation.x = ui_.image_frame->getImage().width() - clickCanvasLocation.x;
        clickLocation.y = ui_.image_frame->getImage().height() - clickCanvasLocation.y;
        break;
      case ROTATE_270:
        clickLocation.x = ui_.image_frame->getImage().height() - clickCanvasLocation.y;
        clickLocation.y = clickCanvasLocation.x;
        break;
      default:
        break;
    }

    pub_mouse_left_->publish(clickLocation);
  }
}

void ImageView::onMouseMovedOnImage(int widget_x, int widget_y)
{
  if (!ui_.info_bar_toggle_button->isChecked()) {
    return;
  }
  pending_hover_ = QPoint(widget_x, widget_y);
  if (!hover_throttle_timer_->isActive()) {
    hover_throttle_timer_->start();
  }
}

void ImageView::onMouseExitedImage()
{
  // Drop any in-flight throttle so we don't immediately overwrite the
  // exit-state placeholder with a stale hover update.
  hover_throttle_timer_->stop();
  pending_hover_.reset();
  if (ui_.info_bar_toggle_button->isChecked()) {
    clearHoverLabel();
  }
}

void ImageView::flushHoverLabel()
{
  if (!pending_hover_.has_value()) {
    return;
  }
  const QPoint widget_pos = *pending_hover_;
  pending_hover_.reset();

  sensor_msgs::msg::Image::ConstSharedPtr msg;
  int rotation_degrees = 0;
  {
    QMutexLocker lock(&latest_msg_mutex_);
    msg = latest_msg_;
    rotation_degrees = latest_rotation_degrees_;
  }
  if (!msg) {
    clearHoverLabel();
    return;
  }
  const auto pixel = detail::mapWidgetToImagePixel(
    widget_pos.x(), widget_pos.y(),
    ui_.image_frame->width(), ui_.image_frame->height(),
    static_cast<int>(msg->width), static_cast<int>(msg->height),
    rotation_degrees);
  if (!pixel) {
    clearHoverLabel();
    return;
  }
  const int x = pixel->x();
  const int y = pixel->y();
  const int x_pad =
    QString::number(std::max(0, static_cast<int>(msg->width) - 1)).size();
  const int y_pad =
    QString::number(std::max(0, static_cast<int>(msg->height) - 1)).size();
  ui_.hover_label->setText(
    tr("Pixel(%1, %2) %3")
    .arg(x, x_pad, 10, NBSP)
    .arg(y, y_pad, 10, NBSP)
    .arg(detail::formatPixelValue(*msg, x, y)));
}

void ImageView::clearHoverLabel()
{
  ui_.hover_label->setText(tr("Pixel —"));
}

void ImageView::onPubTopicChanged()
{
  pub_topic_custom_ = !(ui_.publish_click_location_topic_line_edit->text().isEmpty());
  onMousePublish(ui_.publish_click_location_check_box->isChecked());
}

void ImageView::onHideToolbarChanged(bool hide)
{
  ui_.toolbar_widget->setVisible(!hide);
}

void ImageView::onInfoBarToggled(bool checked)
{
  ui_.info_bar_widget->setVisible(checked);
  // Only track hover while the bar is visible — otherwise every mouse pixel
  // would still wake up onMouseMovedOnImage for nothing.
  ui_.image_frame->setHoverTrackingEnabled(checked);
  if (checked) {
    updateInfoBarStats();
    info_bar_stats_timer_->start();
  } else {
    info_bar_stats_timer_->stop();
    hover_throttle_timer_->stop();
    pending_hover_.reset();
  }
}

void ImageView::onRotateLeft()
{
  const int current = rotate_state_.load(std::memory_order_relaxed);
  int next = current - 1;
  if (next < 0) {
    next = ROTATE_STATE_COUNT - 1;
  }
  rotate_state_.store(static_cast<RotateState>(next), std::memory_order_relaxed);
  syncRotateLabel();
}

void ImageView::onRotateRight()
{
  const int current = rotate_state_.load(std::memory_order_relaxed);
  rotate_state_.store(
    static_cast<RotateState>((current + 1) % ROTATE_STATE_COUNT),
    std::memory_order_relaxed);
  syncRotateLabel();
}

void ImageView::updateInfoBarStats()
{
  sensor_msgs::msg::Image::ConstSharedPtr msg;
  {
    QMutexLocker lock(&latest_msg_mutex_);
    msg = latest_msg_;
  }
  if (msg) {
    ui_.resolution_label->setText(tr("%1×%2").arg(msg->width).arg(msg->height));
    constexpr int MAX_ENCODING_CHARS = 32;
    QString encoding = QString::fromStdString(msg->encoding);
    if (encoding.size() > MAX_ENCODING_CHARS) {
      encoding = encoding.left(MAX_ENCODING_CHARS - 1) + QChar(0x2026);  // …
    }
    ui_.encoding_label->setText(encoding);
  } else {
    ui_.resolution_label->setText(tr("—"));
    ui_.encoding_label->setText(tr("—"));
  }

  std::optional<double> fps;
  {
    QMutexLocker lock(&framerate_mutex_);
    fps = framerate_estimator_.compute(std::chrono::steady_clock::now());
  }
  if (!fps.has_value()) {
    ui_.framerate_label->setText(
      tr("%1 Hz").arg(QStringLiteral("—"), FRAMERATE_FIELD_WIDTH, NBSP));
  } else if (*fps < SUB_HERTZ_FLOOR) {
    ui_.framerate_label->setText(tr("<.05 Hz"));
  } else {
    ui_.framerate_label->setText(tr("%1 Hz").arg(*fps, FRAMERATE_FIELD_WIDTH, 'f', 1));
  }
}

void ImageView::syncRotateLabel()
{
  switch (rotate_state_.load(std::memory_order_relaxed)) {
    default:
    case ROTATE_0:   ui_.rotate_label->setText("0°"); break;
    case ROTATE_90:  ui_.rotate_label->setText("90°"); break;
    case ROTATE_180: ui_.rotate_label->setText("180°"); break;
    case ROTATE_270: ui_.rotate_label->setText("270°"); break;
  }
}

void ImageView::invertPixels(int x, int y)
{
  // Could do 255-conversion_mat_.at<cv::Vec3b>(cv::Point(x,y))[i],
  // but that doesn't work well on gray
  cv::Vec3b & pixel = conversion_mat_.at<cv::Vec3b>(cv::Point(x, y));
  if (pixel[0] + pixel[1] + pixel[2] > 3 * 127) {
    pixel = cv::Vec3b(0, 0, 0);
  } else {
    pixel = cv::Vec3b(255, 255, 255);
  }
}

QList<int> ImageView::getGridIndices(int size) const
{
  QList<int> indices;

  // the spacing between adjacent grid lines
  float grid_width = 1.0f * size / (num_gridlines_ + 1);

  // select grid line(s) closest to the center
  float index;
  if (num_gridlines_ % 2) {  // odd
    indices.append(size / 2);
    // make the center line 2px wide in case of an even resolution
    if (size % 2 == 0) {  // even
      indices.append(size / 2 - 1);
    }
    index = 1.0f * (size - 1) / 2;
  } else {  // even
    index = grid_width * (num_gridlines_ / 2);
    // one grid line before the center
    indices.append(round(index));
    // one grid line after the center
    indices.append(size - 1 - round(index));
  }

  // add additional grid lines from the center to the border of the image
  int lines = (num_gridlines_ - 1) / 2;
  while (lines > 0) {
    index -= grid_width;
    indices.append(round(index));
    indices.append(size - 1 - round(index));
    lines--;
  }

  return indices;
}

void ImageView::overlayGrid()
{
  // vertical gridlines
  QList<int> columns = getGridIndices(conversion_mat_.cols);
  for (QList<int>::const_iterator x = columns.begin(); x != columns.end(); ++x) {
    for (int y = 0; y < conversion_mat_.rows; ++y) {
      invertPixels(*x, y);
    }
  }

  // horizontal gridlines
  QList<int> rows = getGridIndices(conversion_mat_.rows);
  for (QList<int>::const_iterator y = rows.begin(); y != rows.end(); ++y) {
    for (int x = 0; x < conversion_mat_.cols; ++x) {
      invertPixels(x, *y);
    }
  }
}

void ImageView::callbackImage(const sensor_msgs::msg::Image::ConstSharedPtr & img_msg)
{
  // Framerate tracks every arrival regardless of whether the message is
  // displayable (a publisher whose stream is "broken" still has a measurable
  // rate, which is useful diagnostic information).
  const auto now_wall = std::chrono::steady_clock::now();
  {
    QMutexLocker lock(&framerate_mutex_);
    framerate_estimator_.addSample(now_wall);
  }

  // Snapshot the rotation once so it stays consistent across this callback
  // (rotate switch below) and is also what we publish alongside latest_msg_
  // for the hover handler to use.
  const RotateState applied_rotation = rotate_state_.load(std::memory_order_relaxed);
  const int applied_rotation_degrees = applied_rotation * 90;

  // Track whether a colormap replaced the source intensities; if it did,
  // applying sRGB encoding on top would gamma-correct false-color codes,
  // which is not meaningful.
  bool colormap_applied = false;

  // Note: at this point a message could have been either received via the CPU path or with
  //       rosidl::Buffers which are still located on the device (e.g. GPU). In the latter case,
  //       we need to "download" those buffers in order to continue with the pure CPU processing.
  //       Handling this download here ensures that the publisher isn't affected by our
  //       rqt "observer".

  sensor_msgs::msg::Image::ConstSharedPtr msg = img_msg;
  if (msg->data.get_backend_type() != "cpu") {
    auto copy = std::make_shared<sensor_msgs::msg::Image>();
    copy->header = msg->header;
    copy->height = msg->height;
    copy->width = msg->width;
    copy->encoding = msg->encoding;
    copy->is_bigendian = msg->is_bigendian;
    copy->step = msg->step;

    // download the backend buffers (agnostic of the underlying backend implementation)
    copy->data = msg->data.to_vector();
    msg = copy;
  }

  try {
    // First let cv_bridge do its magic
    cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg,
        sensor_msgs::image_encodings::RGB8);
    conversion_mat_ = cv_ptr->image;

    if (num_gridlines_ > 0) {
      overlayGrid();
    }
  } catch (cv_bridge::Exception & e) {
    try {
      // If we're here, there is no conversion that makes sense,
      // but let's try to imagine a few first
      cv_bridge::CvImageConstPtr cv_ptr = cv_bridge::toCvShare(msg);
      if (msg->encoding == "CV_8UC3") {
        // assuming it is rgb
        conversion_mat_ = cv_ptr->image;
      } else if (msg->encoding == "8UC1") {
        // convert gray to rgb
        cv::cvtColor(cv_ptr->image, conversion_mat_, CV_GRAY2RGB);
      } else if (msg->encoding == "16UC1" || msg->encoding == "32FC1") {
        // scale / quantify
        double min = 0;
        double max = ui_.max_range_double_spin_box->value();
        if (msg->encoding == "16UC1") {max *= 1000;}
        if (ui_.dynamic_range_check_box->isChecked()) {
          // dynamically adjust range based on min/max in image
          cv::minMaxLoc(cv_ptr->image, &min, &max);
          if (min == max) {
            // completely homogeneous images are displayed in gray
            min = 0;
            max = 2;
          }
        }
        cv::Mat img_scaled_8u;
        cv::Mat(cv_ptr->image - min).convertTo(img_scaled_8u, CV_8UC1, 255. / (max - min));

        const auto color_scheme_index = ui_.color_scheme_combo_box->currentIndex();
        const auto color_scheme = ui_.color_scheme_combo_box->itemData(color_scheme_index).toInt();

        // convert the scaled image to the selected color scheme;
        // "Gray" (color scheme = -1) being a special case
        if (color_scheme == -1) {
          cv::cvtColor(img_scaled_8u, conversion_mat_, CV_GRAY2RGB);
        } else {
          cv::Mat img_color_scheme;
          cv::applyColorMap(img_scaled_8u, img_color_scheme, color_scheme);
          cv::cvtColor(img_color_scheme, conversion_mat_, CV_BGR2RGB);
          colormap_applied = true;
        }
      } else {
        qWarning("ImageView.callback_image() could not convert image from '%s' to 'rgb8' (%s)",
            msg->encoding.c_str(), e.what());
        ui_.image_frame->setImage(QImage());
        return;
      }
    } catch (cv_bridge::Exception & e) {
      qWarning(
          "ImageView.callback_image() while trying to convert image from '%s' "
          "to 'rgb8' an exception was thrown (%s)",
          msg->encoding.c_str(), e.what());
      ui_.image_frame->setImage(QImage());
      return;
    }
  }

  // Handle rotation (apply the snapshot taken at the top of this callback).
  switch (applied_rotation) {
    case ROTATE_90:
      {
        cv::Mat tmp;
        cv::transpose(conversion_mat_, tmp);
        cv::flip(tmp, conversion_mat_, 1);
        break;
      }
    case ROTATE_180:
      {
        cv::Mat tmp;
        cv::flip(conversion_mat_, tmp, -1);
        conversion_mat_ = tmp;
        break;
      }
    case ROTATE_270:
      {
        cv::Mat tmp;
        cv::transpose(conversion_mat_, tmp);
        cv::flip(tmp, conversion_mat_, 0);
        break;
      }
    default:
      break;
  }

  if (ui_.linear_input_check_box->isChecked() && !colormap_applied) {
    conversion_mat_ = linearToSrgb(conversion_mat_);
  }

  // Publish to the hover-readout path only after a successful conversion;
  // failed frames early-return above so latest_msg_ keeps its previous value.
  {
    QMutexLocker lock(&latest_msg_mutex_);
    latest_msg_ = msg;
    latest_rotation_degrees_ = applied_rotation_degrees;
  }

  // image must be copied since it uses the conversion_mat_ for storage which is
  // asynchronously overwritten in the next callback invocation
  QImage image(conversion_mat_.data, conversion_mat_.cols, conversion_mat_.rows,
    conversion_mat_.step[0], QImage::Format_RGB888);
  ui_.image_frame->setImage(image);

  if (!ui_.zoom_1_push_button->isEnabled()) {
    ui_.zoom_1_push_button->setEnabled(true);
  }
  // Need to update the zoom 1 every new image in case the image aspect ratio changed,
  // though could check and see if the aspect ratio changed or not.
  onZoom1(ui_.zoom_1_push_button->isChecked());
}
}  // namespace rqt_image_view

PLUGINLIB_EXPORT_CLASS(rqt_image_view::ImageView, rqt_gui_cpp::Plugin)
