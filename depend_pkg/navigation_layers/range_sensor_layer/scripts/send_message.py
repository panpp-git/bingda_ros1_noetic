#!/usr/bin/python
import tf
import rospy
from sensor_msgs.msg import Range

if __name__=="__main__":
    try:
        rospy.init_node('sender',anonymous=True)
        r1 = Range()
        r2 = Range()
        tf_broadcaster = tf.TransformBroadcaster()
        pose_quat = tf.transformations.quaternion_from_euler(0,0,0) 

        r1.header.frame_id = 'sonar_1'
        r1.field_of_view = 30*3.14/180
        r1.max_range = 100
        r1.range = 0.4

        r2.header.frame_id = 'sonar_2'
        r2.field_of_view = 30*3.14/180
        r2.max_range = 100
        r2.range = 0.4
        current_time = 0
        pub_sonar1 = rospy.Publisher('/sonar_1', Range, queue_size=10)
        pub_sonar2 = rospy.Publisher('/sonar_2', Range, queue_size=10)

        while not rospy.is_shutdown():
            current_time = rospy.Time.now()
            r1.header.stamp = current_time
            r2.header.stamp = current_time
            pub_sonar1.publish(r1)
            pub_sonar2.publish(r2)
            tf_broadcaster.sendTransform((1,1,0.0),pose_quat,current_time,'sonar_1','base_link')
            tf_broadcaster.sendTransform((1,0.0,0.0),pose_quat,current_time,'sonar_2','base_link')

            rospy.sleep(2)
    except KeyboardInterrupt:
        print("Shutting down")
