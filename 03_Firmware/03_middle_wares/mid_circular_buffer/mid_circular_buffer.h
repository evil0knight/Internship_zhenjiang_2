/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file mid_circular_buffer.h
 *
 * @author YA
 *
 * @brief Declares the byte circular buffer middleware.
 *        声明字节循环缓冲区中间件
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

#ifndef MID_CIRCULAR_BUFFER_H
#define MID_CIRCULAR_BUFFER_H

//******************************** Includes *********************************//

#include <stdbool.h>
#include <stdint.h>

//******************************** Includes *********************************//

//******************************** Defines **********************************//

#define MID_CIRCULAR_BUFFER_SIZE           512U

//******************************** Defines **********************************//

//******************************** Typedef **********************************//

typedef struct
{
    uint8_t data[MID_CIRCULAR_BUFFER_SIZE];
    volatile uint32_t head;
    volatile uint32_t tail;
} circular_buffer_t;

//******************************** Typedef **********************************//

//******************************** Declaring ********************************//

/**
 * @brief 初始化循环缓冲区
 * @param[out] p_buffer 待初始化的循环缓冲区
 */
void mid_circular_buffer_init(circular_buffer_t *p_buffer);

/**
 * @brief 检查循环缓冲区是否为空
 * @param[in] p_buffer 待检查的循环缓冲区
 * @return 缓冲区为空或参数为空时返回 true
 */
bool mid_circular_buffer_is_empty(
    const circular_buffer_t *p_buffer);

/**
 * @brief 检查循环缓冲区是否已满
 * @param[in] p_buffer 待检查的循环缓冲区
 * @return 缓冲区已满时返回 true
 */
bool mid_circular_buffer_is_full(
    const circular_buffer_t *p_buffer);

/**
 * @brief 向循环缓冲区写入一个字节
 * @param[in,out] p_buffer 循环缓冲区
 * @param[in] data 待写入的字节
 * @return 写入成功返回 true，否则返回 false
 */
bool mid_circular_buffer_write(
    circular_buffer_t *p_buffer,
    uint8_t data);

/**
 * @brief 从循环缓冲区读取一个字节
 * @param[in,out] p_buffer 循环缓冲区
 * @param[out] p_data 读取的字节
 * @return 读取成功返回 true，否则返回 false
 */
bool mid_circular_buffer_read(
    circular_buffer_t *p_buffer,
    uint8_t *p_data);

/**
 * @brief 读取循环缓冲区的单调递增头位置
 * @param[in] p_buffer 循环缓冲区
 * @param[out] p_head 当前头位置
 * @return 读取成功返回 true，否则返回 false
 */
bool mid_circular_buffer_get_head(
    const circular_buffer_t *p_buffer,
    uint32_t *p_head);

/**
 * @brief 增加循环缓冲区的头位置
 * @param[in,out] p_buffer 循环缓冲区
 * @param[in] increment 头位置增量
 * @return 增加成功返回 true，否则返回 false
 */
bool mid_circular_buffer_head_increment(
    circular_buffer_t *p_buffer,
    uint32_t increment);

//******************************** Declaring ********************************//

#endif
