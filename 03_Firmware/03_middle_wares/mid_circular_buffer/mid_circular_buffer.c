/******************************************************************************
 * Copyright (C) 2026 Fangzhou Technology, Inc. or its affiliates.
 *
 * All Rights Reserved.
 *
 * @file mid_circular_buffer.c
 *
 * @author YA
 *
 * @brief Implements the byte circular buffer middleware.
 *
 * @version V1.0
 *
 * @note 1 tab == 4 spaces. Keep each line within 80 columns.
 *
 *****************************************************************************/

//******************************** Includes *********************************//

#include "mid_circular_buffer.h"

#include <stddef.h>
#include <string.h>

//******************************** Includes *********************************//

//******************************** Functions ********************************//

/** @details 接口文档见同名头文件声明 */
void mid_circular_buffer_init(circular_buffer_t * const p_buffer)
{
    if (NULL == p_buffer)
    {
        return;
    }

    (void)memset(p_buffer->data, 0, sizeof(p_buffer->data));
    p_buffer->head = 0U;
    p_buffer->tail = 0U;
}

/** @details 接口文档见同名头文件声明 */
bool mid_circular_buffer_is_empty(
    const circular_buffer_t * const p_buffer)
{
    return (NULL == p_buffer) ||
        (p_buffer->head == p_buffer->tail);
}

/** @details 接口文档见同名头文件声明 */
bool mid_circular_buffer_is_full(
    const circular_buffer_t * const p_buffer)
{
    if (NULL == p_buffer)
    {
        return false;
    }

    return ((p_buffer->head - p_buffer->tail) >=
        MID_CIRCULAR_BUFFER_SIZE);
}

/** @details 接口文档见同名头文件声明 */
bool mid_circular_buffer_write(
    circular_buffer_t * const p_buffer,
    const uint8_t data)
{
    if ((NULL == p_buffer) ||
        mid_circular_buffer_is_full(p_buffer))
    {
        return false;
    }

    p_buffer->data[
        p_buffer->head % MID_CIRCULAR_BUFFER_SIZE] = data;
    p_buffer->head++;

    return true;
}

/** @details 接口文档见同名头文件声明 */
bool mid_circular_buffer_read(
    circular_buffer_t * const p_buffer,
    uint8_t * const p_data)
{
    if ((NULL == p_buffer) ||
        (NULL == p_data) ||
        mid_circular_buffer_is_empty(p_buffer))
    {
        return false;
    }

    *p_data = p_buffer->data[
        p_buffer->tail % MID_CIRCULAR_BUFFER_SIZE];
    p_buffer->tail++;

    return true;
}

/** @details 接口文档见同名头文件声明 */
bool mid_circular_buffer_get_head(
    const circular_buffer_t * const p_buffer,
    uint32_t * const p_head)
{
    if ((NULL == p_buffer) || (NULL == p_head))
    {
        return false;
    }

    *p_head = p_buffer->head;
    return true;
}

/** @details 接口文档见同名头文件声明 */
bool mid_circular_buffer_head_increment(
    circular_buffer_t * const p_buffer,
    const uint32_t increment)
{
    if ((NULL == p_buffer) ||
        (MID_CIRCULAR_BUFFER_SIZE < increment))
    {
        return false;
    }

    p_buffer->head += increment;
    return true;
}

//******************************** Functions ********************************//
