/* Import declarations for the IOP test modules. Included (with imports.lst
 * appended) into the generated build-imports.c, the ps2sdk convention.
 * loadcore.h is deliberately not included (clean-room rule: that ps2sdk
 * header mentions another emulator); the module result codes below are the
 * IRX entry-point convention (result & 3). */
#pragma once

#include <irx.h>
#include <intrman.h>
#include <stdio.h>
#include <thbase.h>
#include <thsemap.h>
#include <timrman.h>

#define TEST_MODULE_RESIDENT_END 0
#define TEST_MODULE_NO_RESIDENT_END 1
