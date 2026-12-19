/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2023 FireSourcery

    This file is part of FireSourcery_Library (https://github.com/FireSourcery/FireSourcery_Library).

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/
/******************************************************************************/
/******************************************************************************/
/*!
    @file   HAL_Peripheral.h
    @author FireSourcery
    @brief  Define configurable HAL Peripheral Path
*/
/******************************************************************************/
#ifndef HAL_PERIPHERAL_H
#define HAL_PERIPHERAL_H

/******************************************************************************/
/*!
    @brief
    Dependency inversion by direct inclusion of inline headers
    Peripheral/HAL_Module.h included by:
        -> HAL/Platform/HAL_Module.h
        -> Peripheral/Module.h
*/
/******************************************************************************/
#define XSTR(String) #String
#define STR(String) XSTR(String)

#if     defined(HAL_PERIPHERAL_PATH_DIRECTORY)      /* External directory */
    #define HAL_PERIPHERAL_PATH(File) STR(HAL_PERIPHERAL_PATH_DIRECTORY/File)
#elif   defined(HAL_PERIPHERAL_PATH_PLATFORM)       /* Library platform directory */
    #define HAL_PERIPHERAL_PATH(File) STR(Peripheral/HAL/Platform/HAL_PERIPHERAL_PATH_PLATFORM/File)
#else
    #error "HAL_PERIPHERAL_PATH not defined."
#endif

#ifndef WEAK
    #define WEAK __attribute__((weak))
#endif

#endif
