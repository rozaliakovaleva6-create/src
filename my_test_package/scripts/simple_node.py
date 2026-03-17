#!usr/bin/env python
import rospy

def simple_node():
    rospy.init_node('simple_node')
    pub = rospy.Publisher('chatter', String, queue_size = 10)
    rate = rospy.Rate(1)

    while not rospy.is_shutdown():
        hello_str = "hello world! %s" % rospy.get_time()
        rospy.loginfo("hi!")
        rospy.publish(hello_str)
        rate.sleep()

if __name__ == '__name__':
    try:
        simple_node()
    except rospy.ROSInterruptException:
        pass
