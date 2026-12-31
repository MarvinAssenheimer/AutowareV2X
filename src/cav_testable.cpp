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



    std::vector<autoware::cav_self_test_sandbox::ReceivedTestObject> CavTestable::get_received_test_objects() const
    {
        double age_sec = 0.0;
        const auto received = node_.get_received_test_objects(age_sec);  // siehe unten

        std::vector<autoware::cav_self_test_sandbox::ReceivedTestObject> result;
        result.reserve(received.size());
        for (const auto & o : received) {
            autoware::cav_self_test_sandbox::ReceivedTestObject r;
            r.object.object_id = static_cast<uint8_t>(o.objectID - TEST_OBJECT_ID_BASE);
            r.object.sender_id = o.sender_id;
            r.object.x = o.position_x;
            r.object.y = o.position_y;
            r.object.yaw = o.yawAngle * M_PI / 1800.0;
            r.object.length = o.shape_x / 10.0;
            r.object.width = o.shape_y / 10.0;
            r.object.height = o.shape_z / 10.0;
            r.age_sec = age_sec;
            result.push_back(r);
        }
        return result;
    }

    void CavTestable::send_test_objects(const std::vector<TestObject> & objects)
    {
        if (!node_.app || !node_.app->cp) return;
        std::vector<CpmApplication::Object> converted;
        converted.reserve(objects.size());
        for (const auto & obj : objects) {
            CpmApplication::Object cpm_obj{};
            cpm_obj.position_x = obj.x;
            cpm_obj.position_y = obj.y;
            cpm_obj.shape_x = std::lround(obj.length * 10.0);
            cpm_obj.shape_y = std::lround(obj.width * 10.0);
            cpm_obj.shape_z = std::lround(obj.height * 10.0);
            cpm_obj.orientation_z = std::sin(obj.yaw / 2.0);
            cpm_obj.orientation_w = std::cos(obj.yaw / 2.0);
            converted.push_back(cpm_obj);
        }
        node_.app->cp->setTestObjects(converted);   //  IDs BASE + Order
    }

    void CavTestable::clear_test_state()
    {
        if (node_.app && node_.app->cp) node_.app->cp->clearTestObjects();
        // TODO: injiziertes Objekt wieder entfernen
    }

}  // namespace v2x
