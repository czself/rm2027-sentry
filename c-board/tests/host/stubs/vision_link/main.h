#ifndef RM_VISION_LINK_HOST_MAIN_H
#define RM_VISION_LINK_HOST_MAIN_H

/* The link only stores this opaque HAL handle; no HAL code runs on the host. */
typedef struct { unsigned unused; } UART_HandleTypeDef;

#endif
