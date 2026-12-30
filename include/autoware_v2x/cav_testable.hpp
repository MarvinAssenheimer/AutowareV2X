// Copyright 2026 Marvin Assenheimer

#ifndef AUTOWARE_V2X__CAV_TESTABLE_HPP_
#define AUTOWARE_V2X__CAV_TESTABLE_HPP_

#include <cav_self_test_sandbox/i_cav_testable.hpp>

namespace v2x
{
    class V2XNode;  // Vorwärtsdeklaration, vermeidet den Zirkel mit v2x_node.hpp

    class CavTestable final : public autoware::cav_self_test_sandbox::ICavTestable
    {
    public:
        explicit CavTestable(V2XNode & node) : node_(node) {}
        std::optional<autoware::cav_self_test_sandbox::Pose2D> get_ego_pose() const override;
        std::optional<autoware::cav_self_test_sandbox::PeerPose> get_peer_pose() const override;
        void send_test_objects(const std::vector<autoware::cav_self_test_sandbox::TestObject> &objects);

        std::optional<autoware::cav_self_test_sandbox::ReceivedTestObject>
        get_received_test_object() const override;

        std::optional<autoware::cav_self_test_sandbox::TestObject> get_perceived_test_object() const override;
        void inject_test_object(const autoware::cav_self_test_sandbox::TestObject & object) override;


    private:
        V2XNode & node_;
    };
}  // namespace v2x

#endif  // AUTOWARE_V2X__CAV_TESTABLE_HPP_
