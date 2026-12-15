# rqt_image_view

`rqt_image_view` is an [rqt](https://docs.ros.org/en/rolling/p/rqt/) plugin to view the images published on a `sensor_msgs/msg/Image` topic.
It subscribes through [image_transport](https://docs.ros.org/en/rolling/p/image_transport/), so it can also show compressed streams.

![rqt_image_view](https://raw.githubusercontent.com/ros-visualization/rqt_image_view/rolling-devel/doc/images/overview.png)

```console
$ ros2 run rqt_image_view rqt_image_view /image
```

It can also show depth images with a color map, rotate the image, draw grid lines, save the image and publish the pixels you click.

It is the `rqt` counterpart of [image_view](https://docs.ros.org/en/rolling/p/image_view/), but the two packages are implemented separately.

See the [documentation](https://docs.ros.org/en/rolling/p/rqt_image_view/) for the user guide and tutorials.
