# One sensor as a source of position or of heading (asv_localization, T-301).
string name                   # vn200 | um982

uint8 NONE = 0                # not usable now: `reason`
uint8 WEAK = 1                # usable, but only while nothing better is (VN-200 compass heading)
uint8 GOOD = 2
uint8 quality
string reason                 # why it is not GOOD; for GOOD, a short description

float32 age_s                 # since its last message; NaN = nothing yet
float32 healthy_s             # how long it has been GOOD without a break
