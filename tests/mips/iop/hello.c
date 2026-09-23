/* Minimal IOP module: prints through the stdio library's printf (resolved by
 * the IOP loader via the import table) and unloads itself. */
#include <loadcore.h>

#include "irx_imports.h"

IRX_ID("iop_hello", 1, 1);

int _start(int argc, char *argv[]) {
    (void)argc;
    (void)argv;
    printf("-- TEST BEGIN\n");
    printf("hello from iop\n");
    printf("-- TEST END\n");
    return MODULE_NO_RESIDENT_END;
}
