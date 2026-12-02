#pragma once
#include <cstdint>
enum class OdomStampDisposition { causal, future, invalid };
inline OdomStampDisposition odom_stamp_disposition(int64_t source,int64_t now){
 if(source<=0||now<=0||source>now+100000000LL||now-source>500000000LL)return OdomStampDisposition::invalid;
 return source>now?OdomStampDisposition::future:OdomStampDisposition::causal;
}
