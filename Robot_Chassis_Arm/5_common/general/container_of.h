/**
 ******************************************************************************
 * @file    container_of.h
 * @brief   通过成员指针反推包含它的结构体指针。
 ******************************************************************************
 */

#ifndef CONTAINER_OF_H
#define CONTAINER_OF_H

#include <stddef.h>

#define container_of(ptr, type, member) \
    ((type *)(void *)((char *)(ptr) - offsetof(type, member)))

#endif /* CONTAINER_OF_H */
