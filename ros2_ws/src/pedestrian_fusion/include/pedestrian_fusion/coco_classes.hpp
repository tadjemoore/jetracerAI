#pragma once

#include <vector>
#include <string>

namespace coco_classes {
    const std::vector<std::string> COCO_CLASS_NAMES = {
        "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
        "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
        "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
        "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
        "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
        "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone",
        "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
        "hair drier", "toothbrush"
    };
    
    // Utility function to get class name by ID
    inline std::string get_class_name(int class_id) {
        if (class_id >= 0 && class_id < static_cast<int>(COCO_CLASS_NAMES.size())) {
            return COCO_CLASS_NAMES[class_id];
        }
        return "unknown";
    }
    
    // Constants for common class IDs
    constexpr int PERSON_CLASS_ID = 0;
    constexpr int BICYCLE_CLASS_ID = 1;
    constexpr int CAR_CLASS_ID = 2;
    constexpr int MOTORCYCLE_CLASS_ID = 3;
}
