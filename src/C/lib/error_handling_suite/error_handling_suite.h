#ifndef ERR_HANDLING_SUITE_H
#define ERR_HANDLING_SUITE_H

#define AP_ERR_LOW_BITS     8
#define AP_ERR_STAGE_BITS   8
#define AP_ERR_SWC_BITS     8

#define AP_ERR_LOW_SHIFT    0
#define AP_ERR_STAGE_SHIFT  (AP_ERR_LOW_BITS)
#define AP_ERR_SWC_SHIFT    (AP_ERR_LOW_BITS + AP_ERR_STAGE_BITS)


#define ERR_LOW_STAGE_NOT_APPLICABLE 255

#define EHS_MAKE_ERR(swc, stage, low) \
    ( ((ap_err_t)(swc)   << AP_ERR_SWC_SHIFT)   | \
      ((ap_err_t)(stage) << AP_ERR_STAGE_SHIFT) | \
      ((ap_err_t)(low)   << AP_ERR_LOW_SHIFT) )

#endif