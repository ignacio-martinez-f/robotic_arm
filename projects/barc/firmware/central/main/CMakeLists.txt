idf_component_register(
    SRCS         "main.c" "contract_check.c"
    INCLUDE_DIRS "." "../config" "../../common"
    REQUIRES     "micro_ros_espidf_component"
)
