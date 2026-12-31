#ifndef CPM_APPLICATION_HPP_EUIC2VFR
#define CPM_APPLICATION_HPP_EUIC2VFR

#include "autoware_v2x/application.hpp"
#include "rclcpp/rclcpp.hpp"
#include <boost/asio/io_service.hpp>
#include <boost/asio/steady_timer.hpp>
#include "autoware_perception_msgs/msg/predicted_objects.hpp"
#include "autoware_v2x/positioning.hpp"
#include <vanetza/asn1/cpm.hpp>
#include <mutex>
#include <vector>
#include <atomic>
#include <chrono>


namespace v2x
{
    inline uint64_t macToInt(const vanetza::MacAddress & mac)
    {
        uint64_t v = 0;
        for (const auto b : mac.octets) v = (v << 8) | b;
        return v;
    }

    inline uint64_t macToInt(const vanetza::MacAddress & mac)
    {
        uint64_t v = 0;
        for (const auto b : mac.octets) v = (v << 8) | b;
        return v;
    }

    constexpr int TEST_OBJECT_ID_BASE = 250;

    class V2XNode;
    class CpmApplication : public Application
    {
    public:

        bool getEgoPose(double & x, double & y, double & yaw) const;

        CpmApplication(V2XNode *node, vanetza::Runtime &, bool is_sender);
        PortType port() override;
        std::string uuidToHexString(const unique_identifier_msgs::msg::UUID&);
        void indicate(const DataIndication &, UpPacketPtr) override;
        void set_interval(vanetza::Clock::duration);
        void setAllObjectsOfPersonsAnimalsToSend(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr);
        void updateObjectsList(const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr);
        void updateMGRS(double *, double *);
        void updateRP(double *, double *, double *);
        void updateGenerationTime(int *, long *);
        void updateHeading(double *);
        void printObjectsList(int);
        void send();

        /** Creates the database schema.
         *  Creates tables for cpm_sent, cpm_received
        */
        void createTables();

        /** Inserts CPM into the database.
         *  Constructs and executes queries for inserting the specified CPM data.
         *  @param cpm The CPM to be inserted 
         *  @param table_name The table to insert the CPM into (cpm_sent or cpm_received)
        */
        void insertCpmToCpmTable(vanetza::asn1::Cpm, char*);

        struct Object {
            std::string uuid;
            int objectID; // 0-255 for CPM
            uint64_t sender_id{0};     // CPM header.stationID
            vanetza::Clock::time_point timestamp;
            rclcpp::Time timestamp_ros;
            double position_x;
            double position_y;
            double position_z;
            double orientation_x;
            double orientation_y;
            double orientation_z;
            double orientation_w;
            double twist_linear_x;
            double twist_linear_y;
            double twist_angular_x;
            double twist_angular_y;
            int shape_x;
            int shape_y;
            int shape_z;
            int xDistance;
            int yDistance;
            int xSpeed;
            int ySpeed;
            int yawAngle;
            vanetza::PositionFix position;
            int timeOfMeasurement;
            bool to_send;
            int to_send_trigger;
        };
        std::vector<CpmApplication::Object> objectsList;

        void setTestObjects(const std::vector<Object> & objects);
        void clearTestObjects();

        void setOwnId(uint64_t id);
        void beginOwnTest();
        void endOwnTest();
        bool ownTestAborted() const;
        std::vector<Object> getReceivedTestObjectsStack(double & age_sec) const;
        void clearReceivedTestObjects();

    private:
        std::vector<Object> test_objects_;
        mutable std::mutex received_test_objects_mutex_;
        std::vector<Object> receivedObjectsStack;                    // NICHT loeschen (Live-Stapel)
        std::vector<Object> receivedSelfTestObjectsStack;
        std::chrono::steady_clock::time_point received_test_objects_stamp_{};
        mutable std::mutex test_mutex_;
        std::atomic<uint64_t> own_id_{0};
        std::atomic<bool> own_test_active_{false};
        std::atomic<bool> abort_own_test_{false};

        void schedule_timer();
        void on_timer(vanetza::Clock::time_point);

        V2XNode *node_;
        vanetza::Runtime &runtime_;
        vanetza::Clock::duration cpm_interval_;

        struct Ego_station {
            double mgrs_x;
            double mgrs_y;
            double latitude;
            double longitude;
            double altitude;
            double heading;
        };

        Ego_station ego_;

        mutable std::mutex ego_mutex_;
        bool ego_valid_{false};

        int generationTime_;
        long gdt_timestamp_;

        double objectConfidenceThreshold_;

        bool updating_objects_list_;
        bool sending_;
        bool is_sender_;
        bool reflect_packet_;
        bool include_all_persons_and_animals_;

        int cpm_num_;
        int received_cpm_num_;

        int cpm_object_id_;

        bool use_dynamic_generation_rules_;
    };


}

#endif /* CPM_APPLICATION_HPP_EUIC2VFR */
