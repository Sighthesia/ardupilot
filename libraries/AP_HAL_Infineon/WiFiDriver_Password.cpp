#include "AP_HAL_Infineon.h"

#include "WiFiDriver.h"

using namespace Infineon;

/*
  The WIFI password. AP_Param has no string type, so it is 63 byte valued
  parameters; the string ends at the first zero, which is how an open network
  is expressed (all bytes left at their default of 0).

  This is a separate table only to group the names together: it is registered
  as WIFI_PASS_, so the bytes read as WIFI_PASS_PW1 .. WIFI_PASS_PW63.

  A nested group allows 64 entries but treats index 0 as index 63, so the
  usable range is 1..63. That is exactly the WPA2 passphrase limit, so no
  length is lost.
 */
const AP_Param::GroupInfo WiFiPassword::var_info[] = {
    // @Param: PW1
    // @DisplayName: WIFI password byte 1
    // @Description: First byte of the WIFI password as a raw ASCII code. The password is zero terminated, so leave the unused bytes at 0; if every byte is 0 the module joins an open network.
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW1", 1, WiFiPassword, pw[0], 0),

    // @Param: PW2
    // @DisplayName: WIFI password byte 2
    // @Description: Byte 2 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW2", 2, WiFiPassword, pw[1], 0),

    // @Param: PW3
    // @DisplayName: WIFI password byte 3
    // @Description: Byte 3 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW3", 3, WiFiPassword, pw[2], 0),

    // @Param: PW4
    // @DisplayName: WIFI password byte 4
    // @Description: Byte 4 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW4", 4, WiFiPassword, pw[3], 0),

    // @Param: PW5
    // @DisplayName: WIFI password byte 5
    // @Description: Byte 5 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW5", 5, WiFiPassword, pw[4], 0),

    // @Param: PW6
    // @DisplayName: WIFI password byte 6
    // @Description: Byte 6 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW6", 6, WiFiPassword, pw[5], 0),

    // @Param: PW7
    // @DisplayName: WIFI password byte 7
    // @Description: Byte 7 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW7", 7, WiFiPassword, pw[6], 0),

    // @Param: PW8
    // @DisplayName: WIFI password byte 8
    // @Description: Byte 8 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW8", 8, WiFiPassword, pw[7], 0),

    // @Param: PW9
    // @DisplayName: WIFI password byte 9
    // @Description: Byte 9 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW9", 9, WiFiPassword, pw[8], 0),

    // @Param: PW10
    // @DisplayName: WIFI password byte 10
    // @Description: Byte 10 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW10", 10, WiFiPassword, pw[9], 0),

    // @Param: PW11
    // @DisplayName: WIFI password byte 11
    // @Description: Byte 11 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW11", 11, WiFiPassword, pw[10], 0),

    // @Param: PW12
    // @DisplayName: WIFI password byte 12
    // @Description: Byte 12 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW12", 12, WiFiPassword, pw[11], 0),

    // @Param: PW13
    // @DisplayName: WIFI password byte 13
    // @Description: Byte 13 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW13", 13, WiFiPassword, pw[12], 0),

    // @Param: PW14
    // @DisplayName: WIFI password byte 14
    // @Description: Byte 14 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW14", 14, WiFiPassword, pw[13], 0),

    // @Param: PW15
    // @DisplayName: WIFI password byte 15
    // @Description: Byte 15 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW15", 15, WiFiPassword, pw[14], 0),

    // @Param: PW16
    // @DisplayName: WIFI password byte 16
    // @Description: Byte 16 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW16", 16, WiFiPassword, pw[15], 0),

    // @Param: PW17
    // @DisplayName: WIFI password byte 17
    // @Description: Byte 17 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW17", 17, WiFiPassword, pw[16], 0),

    // @Param: PW18
    // @DisplayName: WIFI password byte 18
    // @Description: Byte 18 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW18", 18, WiFiPassword, pw[17], 0),

    // @Param: PW19
    // @DisplayName: WIFI password byte 19
    // @Description: Byte 19 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW19", 19, WiFiPassword, pw[18], 0),

    // @Param: PW20
    // @DisplayName: WIFI password byte 20
    // @Description: Byte 20 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW20", 20, WiFiPassword, pw[19], 0),

    // @Param: PW21
    // @DisplayName: WIFI password byte 21
    // @Description: Byte 21 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW21", 21, WiFiPassword, pw[20], 0),

    // @Param: PW22
    // @DisplayName: WIFI password byte 22
    // @Description: Byte 22 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW22", 22, WiFiPassword, pw[21], 0),

    // @Param: PW23
    // @DisplayName: WIFI password byte 23
    // @Description: Byte 23 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW23", 23, WiFiPassword, pw[22], 0),

    // @Param: PW24
    // @DisplayName: WIFI password byte 24
    // @Description: Byte 24 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW24", 24, WiFiPassword, pw[23], 0),

    // @Param: PW25
    // @DisplayName: WIFI password byte 25
    // @Description: Byte 25 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW25", 25, WiFiPassword, pw[24], 0),

    // @Param: PW26
    // @DisplayName: WIFI password byte 26
    // @Description: Byte 26 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW26", 26, WiFiPassword, pw[25], 0),

    // @Param: PW27
    // @DisplayName: WIFI password byte 27
    // @Description: Byte 27 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW27", 27, WiFiPassword, pw[26], 0),

    // @Param: PW28
    // @DisplayName: WIFI password byte 28
    // @Description: Byte 28 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW28", 28, WiFiPassword, pw[27], 0),

    // @Param: PW29
    // @DisplayName: WIFI password byte 29
    // @Description: Byte 29 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW29", 29, WiFiPassword, pw[28], 0),

    // @Param: PW30
    // @DisplayName: WIFI password byte 30
    // @Description: Byte 30 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW30", 30, WiFiPassword, pw[29], 0),

    // @Param: PW31
    // @DisplayName: WIFI password byte 31
    // @Description: Byte 31 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW31", 31, WiFiPassword, pw[30], 0),

    // @Param: PW32
    // @DisplayName: WIFI password byte 32
    // @Description: Byte 32 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW32", 32, WiFiPassword, pw[31], 0),

    // @Param: PW33
    // @DisplayName: WIFI password byte 33
    // @Description: Byte 33 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW33", 33, WiFiPassword, pw[32], 0),

    // @Param: PW34
    // @DisplayName: WIFI password byte 34
    // @Description: Byte 34 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW34", 34, WiFiPassword, pw[33], 0),

    // @Param: PW35
    // @DisplayName: WIFI password byte 35
    // @Description: Byte 35 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW35", 35, WiFiPassword, pw[34], 0),

    // @Param: PW36
    // @DisplayName: WIFI password byte 36
    // @Description: Byte 36 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW36", 36, WiFiPassword, pw[35], 0),

    // @Param: PW37
    // @DisplayName: WIFI password byte 37
    // @Description: Byte 37 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW37", 37, WiFiPassword, pw[36], 0),

    // @Param: PW38
    // @DisplayName: WIFI password byte 38
    // @Description: Byte 38 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW38", 38, WiFiPassword, pw[37], 0),

    // @Param: PW39
    // @DisplayName: WIFI password byte 39
    // @Description: Byte 39 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW39", 39, WiFiPassword, pw[38], 0),

    // @Param: PW40
    // @DisplayName: WIFI password byte 40
    // @Description: Byte 40 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW40", 40, WiFiPassword, pw[39], 0),

    // @Param: PW41
    // @DisplayName: WIFI password byte 41
    // @Description: Byte 41 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW41", 41, WiFiPassword, pw[40], 0),

    // @Param: PW42
    // @DisplayName: WIFI password byte 42
    // @Description: Byte 42 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW42", 42, WiFiPassword, pw[41], 0),

    // @Param: PW43
    // @DisplayName: WIFI password byte 43
    // @Description: Byte 43 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW43", 43, WiFiPassword, pw[42], 0),

    // @Param: PW44
    // @DisplayName: WIFI password byte 44
    // @Description: Byte 44 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW44", 44, WiFiPassword, pw[43], 0),

    // @Param: PW45
    // @DisplayName: WIFI password byte 45
    // @Description: Byte 45 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW45", 45, WiFiPassword, pw[44], 0),

    // @Param: PW46
    // @DisplayName: WIFI password byte 46
    // @Description: Byte 46 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW46", 46, WiFiPassword, pw[45], 0),

    // @Param: PW47
    // @DisplayName: WIFI password byte 47
    // @Description: Byte 47 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW47", 47, WiFiPassword, pw[46], 0),

    // @Param: PW48
    // @DisplayName: WIFI password byte 48
    // @Description: Byte 48 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW48", 48, WiFiPassword, pw[47], 0),

    // @Param: PW49
    // @DisplayName: WIFI password byte 49
    // @Description: Byte 49 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW49", 49, WiFiPassword, pw[48], 0),

    // @Param: PW50
    // @DisplayName: WIFI password byte 50
    // @Description: Byte 50 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW50", 50, WiFiPassword, pw[49], 0),

    // @Param: PW51
    // @DisplayName: WIFI password byte 51
    // @Description: Byte 51 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW51", 51, WiFiPassword, pw[50], 0),

    // @Param: PW52
    // @DisplayName: WIFI password byte 52
    // @Description: Byte 52 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW52", 52, WiFiPassword, pw[51], 0),

    // @Param: PW53
    // @DisplayName: WIFI password byte 53
    // @Description: Byte 53 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW53", 53, WiFiPassword, pw[52], 0),

    // @Param: PW54
    // @DisplayName: WIFI password byte 54
    // @Description: Byte 54 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW54", 54, WiFiPassword, pw[53], 0),

    // @Param: PW55
    // @DisplayName: WIFI password byte 55
    // @Description: Byte 55 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW55", 55, WiFiPassword, pw[54], 0),

    // @Param: PW56
    // @DisplayName: WIFI password byte 56
    // @Description: Byte 56 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW56", 56, WiFiPassword, pw[55], 0),

    // @Param: PW57
    // @DisplayName: WIFI password byte 57
    // @Description: Byte 57 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW57", 57, WiFiPassword, pw[56], 0),

    // @Param: PW58
    // @DisplayName: WIFI password byte 58
    // @Description: Byte 58 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW58", 58, WiFiPassword, pw[57], 0),

    // @Param: PW59
    // @DisplayName: WIFI password byte 59
    // @Description: Byte 59 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW59", 59, WiFiPassword, pw[58], 0),

    // @Param: PW60
    // @DisplayName: WIFI password byte 60
    // @Description: Byte 60 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW60", 60, WiFiPassword, pw[59], 0),

    // @Param: PW61
    // @DisplayName: WIFI password byte 61
    // @Description: Byte 61 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW61", 61, WiFiPassword, pw[60], 0),

    // @Param: PW62
    // @DisplayName: WIFI password byte 62
    // @Description: Byte 62 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW62", 62, WiFiPassword, pw[61], 0),

    // @Param: PW63
    // @DisplayName: WIFI password byte 63
    // @Description: Byte 63 of the WIFI password
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("PW63", 63, WiFiPassword, pw[62], 0),

    AP_GROUPEND
};
