from roslaunch import rlutil, parent, configure_logging
import rospy
import time
import xml.etree.ElementTree as ET

##@var DEFAULT_WAIT_TIME
DEFAULT_WAIT_TIME = 0.1

##A class to write in a log the behavior of a feature and its parents'
class FeatureControl:


    ##The constructor
    #
    #@param self The object pointer
    #@param filepath String indicating the path to the studied feature
    #@param feature_name String indicating the name of the studied feature
    #@param sleep_time_on_start Float which default value is #DEFAULT_WAIT_TIME
    #@param sleep_time_on_stop Float which default value is #DEFAULT_WAIT_TIME
    def __init__(self, filepath, feature_name, sleep_time_on_start=DEFAULT_WAIT_TIME,
                 sleep_time_on_stop=DEFAULT_WAIT_TIME, launch_args=None):
        self.uuid = rlutil.get_or_generate_uuid(None, False)
        configure_logging(self.uuid)
        self.filepath = filepath
        self.launch_args = list(launch_args or [])
        self.Launch = self.create_launch_parent()
        self.FeatureName = feature_name
        self.sleep_time_on_start = sleep_time_on_start
        self.sleep_time_on_stop = sleep_time_on_stop


    def create_launch_parent(self):
        if not self.launch_args:
            return parent.ROSLaunchParent(self.uuid, [self.filepath])
        # Kinetic expects filenames, not (filename, arguments) pairs.
        # A short XML include passes the arguments without changing the chosen file.
        launch = ET.Element("launch")
        include = ET.SubElement(launch, "include", {"file": self.filepath})
        for assignment in self.launch_args:
            name, separator, value = assignment.partition(":=")
            if not separator or not name:
                raise ValueError("Launch arguments must use name:=value")
            ET.SubElement(include, "arg", {"name": name, "value": value})
        wrapper = ET.tostring(launch, encoding="utf-8").decode("utf-8")
        return parent.ROSLaunchParent(self.uuid, [], roslaunch_strs=[wrapper])

    ##A method to start the feature and its parents, and write the status of the name of the feature and of nodes in a log.
    #@param self The object pointer
    def start(self):
        if self.filepath != "":
            self.uuid = rlutil.get_or_generate_uuid(None, False)
            configure_logging(self.uuid)
            self.Launch = self.create_launch_parent()
            self.Launch.start()
            rospy.loginfo("%s: Started feature - %s", rospy.get_name(), self.FeatureName)
            time.sleep(self.sleep_time_on_start)

    ##A method to stop the feature and its parents, and write the status of the name of the feature and of nodes in a log.
    #@param self The object pointer
    def stop(self):
        if self.filepath != "":
            self.Launch.shutdown()
            rospy.loginfo("%s: Stopped feature - %s", rospy.get_name(), self.FeatureName)
            time.sleep(self.sleep_time_on_stop)
