// Copyright 2026 TanLoc
// SPDX-License-Identifier: Apache-2.0

/* Humble rclpy omits the DDS publisher GID from message metadata. */
#include <string.h>

#include <geometry_msgs/msg/detail/twist_stamped__functions.h>
#include <rcl/subscription.h>

int amr_take_velocity(const rcl_subscription_t *sub, double values[6], int64_t stamps[3],
                      uint8_t gid[24], char frame[160], int stamped)
{
    _Static_assert(RMW_GID_STORAGE_SIZE == 24, "unexpected RMW GID size");
    geometry_msgs__msg__Twist raw = {0};
    geometry_msgs__msg__TwistStamped message;
    if (stamped && !geometry_msgs__msg__TwistStamped__init(&message)) {
        return -1;
    }
    rmw_message_info_t info = {0};
    rcl_ret_t rc = rcl_take(sub, stamped ? (void *)&message : (void *)&raw, &info, NULL);
    int result = -1;
    if (rc == RCL_RET_SUBSCRIPTION_TAKE_FAILED) {
        result = 0;
    } else if (rc == RCL_RET_OK && (!stamped || message.header.frame_id.size < 160)) {
        geometry_msgs__msg__Twist twist = stamped ? message.twist : raw;
        double components[] = {twist.linear.x, twist.linear.y, twist.linear.z,
                               twist.angular.x, twist.angular.y, twist.angular.z};
        memcpy(values, components, sizeof(components));
        stamps[0] = info.source_timestamp;
        stamps[1] = info.received_timestamp;
        if (stamped) {
            stamps[2] = (int64_t)message.header.stamp.sec * 1000000000 +
                message.header.stamp.nanosec;
            memcpy(frame, message.header.frame_id.data, message.header.frame_id.size + 1);
        }
        memcpy(gid, info.publisher_gid.data, sizeof(info.publisher_gid.data));
        result = 1;
    }
    if (stamped) {
        geometry_msgs__msg__TwistStamped__fini(&message);
    }
    return result;
}
