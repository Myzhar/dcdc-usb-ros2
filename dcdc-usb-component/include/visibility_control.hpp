//  Copyright 2026 Walter Lucetti
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
////////////////////////////////////////////////////////////////////////////////

#ifndef VISIBILITY_CONTROL_HPP_
#define VISIBILITY_CONTROL_HPP_

#ifdef __cplusplus
extern "C"
{
#endif

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define DCDC_USB_COMPONENTS_EXPORT __attribute__ ((dllexport))
    #define DCDC_USB_COMPONENTS_IMPORT __attribute__ ((dllimport))
  #else
    #define DCDC_USB_COMPONENTS_EXPORT __declspec(dllexport)
    #define DCDC_USB_COMPONENTS_IMPORT __declspec(dllimport)
  #endif
  #ifdef DCDC_USB_COMPONENTS_BUILDING_DLL
    #define DCDC_USB_COMPONENTS_PUBLIC DCDC_USB_COMPONENTS_EXPORT
  #else
    #define DCDC_USB_COMPONENTS_PUBLIC DCDC_USB_COMPONENTS_IMPORT
  #endif
  #define DCDC_USB_COMPONENTS_PUBLIC_TYPE DCDC_USB_COMPONENTS_PUBLIC
  #define DCDC_USB_COMPONENTS_LOCAL
#else
  #define DCDC_USB_COMPONENTS_EXPORT __attribute__ ((visibility("default")))
  #define DCDC_USB_COMPONENTS_IMPORT
  #if __GNUC__ >= 4
    #define DCDC_USB_COMPONENTS_PUBLIC __attribute__ ((visibility("default")))
    #define DCDC_USB_COMPONENTS_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define DCDC_USB_COMPONENTS_PUBLIC
    #define DCDC_USB_COMPONENTS_LOCAL
  #endif
  #define DCDC_USB_COMPONENTS_PUBLIC_TYPE
#endif

#ifdef __cplusplus
}
#endif

#endif  // VISIBILITY_CONTROL_HPP_
