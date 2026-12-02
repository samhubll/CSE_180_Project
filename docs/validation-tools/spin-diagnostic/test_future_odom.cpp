#include <cassert>
#include <iostream>
#include "future_odom.hpp"
int main(){using D=OdomStampDisposition;const int64_t n=1000000000LL;
 assert(odom_stamp_disposition(n,n)==D::causal);
 assert(odom_stamp_disposition(n+3000000,n)==D::future);
 assert(odom_stamp_disposition(n+100000000,n)==D::future);
 assert(odom_stamp_disposition(n+100000001,n)==D::invalid);
 assert(odom_stamp_disposition(n-500000000,n)==D::causal);
 assert(odom_stamp_disposition(n-500000001,n)==D::invalid);
 assert(odom_stamp_disposition(0,n)==D::invalid);
 assert(odom_stamp_disposition(n,0)==D::invalid);
 int64_t accepted=n;unsigned skipped=0;
 auto sample=[&](int64_t t,int64_t now){auto d=odom_stamp_disposition(t,now);if(d==D::future){++skipped;return;}if(d==D::causal)accepted=t;};
 sample(n+3000000,n);assert(accepted==n&&skipped==1); // benignfuture cannotreplace causalstop endpoint
 sample(n+36000000,n+36000000);assert(accepted==n+36000000&&skipped==1); // nextcausalsampleadvances withoutreset
 assert(accepted<=n+36000000); // neverfuture credit
 std::cout<<"11 temporal boundary/causal-stop regression checks passed; no ROS initialized\n";
}
