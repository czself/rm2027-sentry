#ifndef RM_DELIVER_HOST_CAN_H
#define RM_DELIVER_HOST_CAN_H

typedef struct { unsigned unused; } CAN_HandleTypeDef;
typedef struct { unsigned unused; } CAN_TxHeaderTypeDef;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

#endif /* RM_DELIVER_HOST_CAN_H */
