Using rqt_image_view
====================

``rqt_image_view`` is an `rqt <https://docs.ros.org/en/rolling/p/rqt/>`_ plugin
that shows the images published on a ``sensor_msgs/msg/Image`` topic.
It subscribes through
`image_transport <https://docs.ros.org/en/rolling/p/image_transport/>`_, so it
can also show compressed streams.

.. image:: images/overview.png
   :alt: rqt_image_view showing a camera image, with the toolbar on top and
         the info bar at the bottom.

How it works
------------

.. image:: images/data_flow.png
   :alt: The image topic goes through an image_transport subscriber and
         cv_bridge, then the grid, rotation and sRGB steps, and is drawn in
         the window. Clicks on the image are published as
         geometry_msgs/msg/Point.

Each image is converted to RGB with ``cv_bridge``.
Images with a generic encoding are also shown: ``8UC1`` in gray levels and
``8UC3`` as RGB.
Depth images (``16UC1`` and ``32FC1``) are scaled to 8 bits and can be shown
with a color map.
Then the grid lines, the rotation and the sRGB encoding are applied, in that
order, and the image is drawn scaled to the window.

Starting it
-----------

As a standalone window, optionally with the topic to show:

.. code-block:: console

   $ ros2 run rqt_image_view rqt_image_view /image

Or open ``rqt`` and choose :menuselection:`Plugins --> Visualization -->
Image View`.
In ``rqt`` you can open several image views and dock them side by side; the
second one is titled *Image View (2)*, and so on.

The standalone window accepts the usual ``rqt`` options.
For example, ``--clear-config`` starts with the default settings.

The toolbar
-----------

.. image:: images/toolbar.png
   :alt: The toolbar with numbered controls.

1. **Topic**: the image topic to show.
   See `Topics and transports`_.
2. **Refresh topics**: update the topic list.
3. **Original zoom**: show the image at its real size, one screen pixel per
   image pixel.
   If the window is smaller, scroll bars appear.
   The button is enabled when the first image arrives.
4. **Grid lines**: number of horizontal and vertical lines drawn over the
   image, from 0 to 20.
   The lines invert the pixels under them so that they are visible on dark and
   bright images.
5. **Dynamic depth range**: for depth images, use the smallest and largest
   value of each image as black and white.
6. **Max depth**: for depth images, the value shown as white when the dynamic
   range is off, in meters.
   ``32FC1`` images are taken as meters and ``16UC1`` images as millimeters.
7. **Save as image**: save the image as it is shown (with grid lines and
   rotation, at the original resolution) as PNG, JPEG, BMP or TIFF.
8. **Info bar**: show or hide the info bar.
9. **Publish click location**: publish the pixel that you click.
   See `Publishing click locations`_.
10. **Click location topic**: the topic for the click locations.
11. **Smooth scaling**: smooth the image when it is scaled, instead of showing
    sharp pixels.
12. **Linear input**: for sensors that output linear light values, apply the
    sRGB encoding so that the image does not look too dark.
    It has no effect when a color map is used.
13. **Rotate left** and **rotate right**: rotate the image in steps of 90
    degrees.
    The current rotation is shown between the buttons.
14. **Color map**: for depth images, the OpenCV color map used to show the
    distances.
    ``Gray`` shows them in gray levels.

To hide the toolbar, right-click on the image and check *Hide toolbar*.
Do the same to show it again.

The info bar
------------

The info bar shows, from left to right:

* the resolution of the image (width × height);
* the encoding from the message, for example ``rgb8`` or ``32FC1``;
* the rate at which images are received;
* the pixel under the mouse, in the coordinates of the original image, and its
  value as it is in the message: the color channels, or the distance for depth
  images.

Topics and transports
---------------------

The topic list shows the ``sensor_msgs/msg/Image`` topics, and one more entry
for each transport available for them, for example ``/camera/image/compressed``
for the ``compressed`` transport.
Choose the transport entry to receive the compressed stream; ``rqt_image_view``
decompresses it.

* Topics whose name has a part that starts with an underscore are hidden, as in
  ``ros2 topic list``.
* The list is read when the plugin starts and when you press *Refresh topics*.
  If a topic is published later, press the button.
* On the command line, pass the base topic, for example ``/camera/image``,
  and choose the transport from the list.
* The subscription uses the *sensor data* QoS: best effort, so it receives
  images from both reliable and best effort publishers.

Publishing click locations
--------------------------

When *Publish click location* is checked, each left click on the image is
published as a ``geometry_msgs/msg/Point``:

* ``x`` and ``y`` are the pixel in the original image, before the rotation;
* ``z`` is always 0.

The topic is the image topic followed by ``_mouse_left``, for example
``/image_mouse_left``.
With a transport, the transport topic is used, for example
``/camera/image/compressed_mouse_left``.
To use another topic, type it in the field next to the check box and press
Enter.
Leave the field empty to go back to the automatic name.

Saved settings
--------------

The settings are saved with the ``rqt`` perspective and restored the next time:
the topic, the original zoom, the grid lines, the depth range, the color map,
the click location options, the smooth scaling, the linear input, the
rotation, the info bar and whether the toolbar is hidden.
A topic given on the command line takes precedence over the saved one.
