Tutorials
=========

Each tutorial uses several terminals.
Source your ROS 2 installation in each new terminal.

.. contents::
   :local:

Viewing a camera
----------------

This tutorial uses the ``cam2image`` demo of ``image_tools``, which can
publish a synthetic image without a camera.

1. In the first terminal, publish images of moving burgers on ``/image``:

   .. code-block:: console

      $ ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p width:=640 -p height:=480

2. In a second terminal, start ``rqt_image_view`` with the topic:

   .. code-block:: console

      $ ros2 run rqt_image_view rqt_image_view /image

   The burgers move across the window.

3. Click the info bar button (the light bulb, the last button of the first
   row) and move the mouse over the image.
   The bottom line shows the resolution, the encoding, the rate and the pixel
   under the mouse:

   .. image:: images/info_bar.png
      :alt: Info bar showing 640×480, bgr8, the rate and the pixel under the
            mouse with its R, G and B values.

4. Set the grid lines to ``3`` and press the rotate right button once.
   The image is shown rotated by 90 degrees with a 4 × 4 grid:

   .. image:: images/grid_rotate.png
      :alt: The burger image rotated by 90 degrees with three grid lines in
            each direction.

5. Press *Save as image* and save the file as ``burgers.png``.
   The file has the grid and the rotation: it is 480 × 640 pixels.

6. Stop both programs with ``Ctrl+C``.

Viewing a compressed stream
---------------------------

Over a network, a compressed stream needs much less bandwidth.
``image_transport`` publishes it on extra topics next to the raw one.

1. In the first terminal, start the camera as in the first tutorial:

   .. code-block:: console

      $ ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p width:=640 -p height:=480

2. ``cam2image`` only publishes the raw image.
   In a second terminal, republish it on ``/camera/image`` with every
   transport installed:

   .. code-block:: console

      $ ros2 run image_transport republish --ros-args -r in:=/image -r out:=/camera/image

3. In a third terminal, start ``rqt_image_view``:

   .. code-block:: console

      $ ros2 run rqt_image_view rqt_image_view

4. Press *Refresh topics* and open the topic list.
   Next to ``/camera/image`` there is one entry per transport:

   .. image:: images/topics.png
      :alt: Topic list with /camera/image and its compressed,
            compressedDepth, resized, theora and zstd transports.

   The transports in the list depend on the plugins installed.

5. Choose ``/camera/image/compressed``.
   The image is the same, but now it arrives as JPEG and is decompressed by
   ``rqt_image_view``.

6. Stop the three programs with ``Ctrl+C``.

Viewing a depth image
---------------------

Depth cameras publish the distance of each pixel, usually as ``32FC1``
(meters) or ``16UC1`` (millimeters).
This tutorial publishes a fake depth image: a wall at 4 m, a floor that gets
closer, and a ball at 1.5 m that moves from side to side.

1. Save this script as ``fake_depth.py``:

   .. code-block:: python
      :caption: fake_depth.py

      import numpy as np
      import rclpy
      from rclpy.node import Node
      from rclpy.qos import qos_profile_sensor_data
      from sensor_msgs.msg import Image


      class FakeDepth(Node):

          def __init__(self):
              super().__init__('fake_depth')
              self.publisher = self.create_publisher(Image, 'depth', qos_profile_sensor_data)
              self.timer = self.create_timer(0.1, self.publish)
              self.t = 0.0

          def publish(self):
              width, height = 320, 240
              x, y = np.meshgrid(np.arange(width), np.arange(height))
              # A wall at 4 m and a floor that gets closer towards the bottom.
              depth = np.full((height, width), 4.0, dtype=np.float32)
              floor = y > height / 2
              depth[floor] = 4.0 - 3.5 * (y[floor] - height / 2) / (height / 2)
              # A ball at 1.5 m that moves from side to side.
              cx = width / 2 + 100 * np.sin(self.t)
              ball = (x - cx) ** 2 + (y - 130) ** 2 < 35 ** 2
              depth[ball] = 1.5
              self.t += 0.1

              msg = Image()
              msg.header.stamp = self.get_clock().now().to_msg()
              msg.header.frame_id = 'camera'
              msg.height, msg.width = height, width
              msg.encoding = '32FC1'
              msg.step = width * 4
              msg.data = depth.tobytes()
              self.publisher.publish(msg)


      def main():
          rclpy.init()
          rclpy.spin(FakeDepth())


      if __name__ == '__main__':
          main()

2. In the first terminal, run it:

   .. code-block:: console

      $ python3 fake_depth.py

3. In a second terminal, start ``rqt_image_view`` and turn on the info bar:

   .. code-block:: console

      $ ros2 run rqt_image_view rqt_image_view /depth

   The image is dark: *Max depth* is 10 m, so the wall at 4 m is shown as
   dark gray.

4. Set *Max depth* to ``4.00``.
   Now the wall is white and the ball, closer, is darker.
   Move the mouse over the ball: the info bar shows ``value:1.5``, the
   distance in meters.

5. Choose ``Jet`` in the color map list.
   Close objects are blue and far ones are red:

   .. image:: images/depth.png
      :alt: The depth image with the Gray color map on the left and the Jet
            color map on the right.

6. Check *Dynamic depth range*.
   The colors now go from the closest to the farthest value in each image,
   and *Max depth* is disabled.

7. Stop both programs with ``Ctrl+C``.

Publishing click locations
--------------------------

Click locations are useful to pick a point in an image for another node, for
example a target to track.

1. In the first terminal, start the camera:

   .. code-block:: console

      $ ros2 run image_tools cam2image --ros-args -p burger_mode:=true -p width:=640 -p height:=480

2. In a second terminal, start ``rqt_image_view``:

   .. code-block:: console

      $ ros2 run rqt_image_view rqt_image_view /image

3. Check the first check box of the second row.
   The field next to it shows the topic, ``/image_mouse_left``.

4. In a third terminal, print the click locations:

   .. code-block:: console

      $ ros2 topic echo /image_mouse_left

5. Click on the top left corner of the image, and then near the middle.
   The third terminal prints the pixels, for example:

   .. code-block:: console

      x: 4.0
      y: 6.0
      z: 0.0
      ---
      x: 304.0
      y: 228.0
      z: 0.0
      ---

   The values are pixels of the original image, whatever the size of the
   window.

6. Stop the three programs with ``Ctrl+C``.
