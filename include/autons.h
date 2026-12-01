#pragma once

#include "mikLib/globals.h"

void default_constants(void);

std::string blue_close_winpoint(bool calibrate, mik::auto_variation var, bool get_name );
std::string blue_close_two_goalpin(bool calibrate, mik::auto_variation var, bool get_name );
std::string blue_far_two_goalpin(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_close_two_goalpin(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_far_two_goalpin(bool calibrate, mik::auto_variation var, bool get_name );
std::string blue_close_elim(bool calibrate, mik::auto_variation var, bool get_name );
std::string blue_far_winpointV1(bool calibrate, mik::auto_variation var, bool get_name );
std::string blue_far_elim(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_close_winpoint(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_close_sawp(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_close_elim(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_far_winpoint(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_far_sawp(bool calibrate, mik::auto_variation var, bool get_name );
std::string red_far_elim(bool calibrate, mik::auto_variation var, bool get_name );
std::string skills(bool calibrate, mik::auto_variation var, bool get_name );