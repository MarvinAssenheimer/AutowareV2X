// Copyright 2026 Marvin Assenheimer

#include "autoware_v2x/cav_testable.hpp"

#include "autoware_v2x/v2x_node.hpp"

namespace v2x
{
    std::optional<autoware::cav_self_test_sandbox::Pose2D> CavTestable::get_ego_pose() const
    {
        return node_.get_ego_pose();
    }

    std::optional<autoware::cav_self_test_sandbox::PeerPose> CavTestable::get_peer_pose() const
    {
        return node_.get_peer_pose();
    }

    void CavTestable::send_test_objects(
        const std::vector<autoware::cav_self_test_sandbox::TestObject> &objects)
    {
        std::vector<CpmApplication::Object> converted_objects;

        for (const auto &obj : objects)
        {
            CpmApplication::Object cpm_obj;

            cpm_obj.objectID = TEST_OBJECT_ID_BASE; // TODO erhöhen und reseten
            
            cpm_obj.position_x = obj.x;
            cpm_obj.position_y = obj.y;

            // Dimensionen entsprechend der CPM-Datenstruktur
            cpm_obj.shape_x = obj.length * 10.0;
            cpm_obj.shape_y = obj.width * 10.0;
            cpm_obj.shape_z = obj.height * 10.0;

            // Yaw in Quaternion umwandeln
            cpm_obj.orientation_x = 0.0;
            cpm_obj.orientation_y = 0.0;
            cpm_obj.orientation_z = std::sin(obj.yaw / 2.0);
            cpm_obj.orientation_w = std::cos(obj.yaw / 2.0);

            converted_objects.push_back(cpm_obj);
        }

        node_.publishObjects(&converted_objects, 0);
    }

    std::optional<autoware::cav_self_test_sandbox::ReceivedTestObject>
    CavTestable::get_received_test_object() const
    {
        return node_.get_received_test_object();
    }
}  // namespace v2x
