#ifndef ERR_HANDLING_SUITE_H
#define ERR_HANDLING_SUITE_H

#define AP_ERR_SWC_SHIFT   16
#define AP_ERR_STAGE_SHIFT 8

#define ERR_LOW_STAGE_NOT_APPLICABLE -10

#define AP_MAKE_ERR(swc, stage, low) \
    (((swc) << AP_ERR_SWC_SHIFT) | ((stage) << AP_ERR_STAGE_SHIFT) | (low))

#endif