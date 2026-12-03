# Defining this function initializes no ROS node and sends no request.
arm_f4_parameter_executor() {
 local directory=$1 node=$2 label=$3 actual_rc
 [[ $node == /f4_prephase_probe || $node == /search ]] || return 2
 [[ $label =~ ^[a-z][a-z-]*$ ]] || return 2
 [[ ! -e "$directory/$label-armed.stdout" && ! -e "$directory/$label-armed.stderr" && ! -e "$directory/$label-armed.command.json" ]] || return 2
 if timeout --signal=TERM --kill-after=3 30 ros2 param get "$node" use_sim_time \
  > "$directory/$label-armed.stdout" 2> "$directory/$label-armed.stderr"; then
  actual_rc=0
 else
  actual_rc=$?
 fi
 ruby -rjson -rtime -rdigest - "$directory" "$node" "$label" "$actual_rc" <<'ARM'
directory,node,label,rc=ARGV;rc=Integer(rc)
stdout=File.join(directory,label+'-armed.stdout');stderr=File.join(directory,label+'-armed.stderr')
reply=File.read(stdout);typed_true=rc==0&&reply.match?(/\A\s*Boolean value is:\s*true\s*\z/i)
result={scope:'Actual bounded parameter-service reply only; not positive RGB/depth/TF or fault acceptance',
  utc:Time.now.utc.iso8601(6),node:node,parameter:'use_sim_time',
  command:['timeout','--signal=TERM','--kill-after=3','30','ros2','param','get',node,'use_sim_time'],
  actual_exit:rc,stdout_path:stdout,stderr_path:stderr,
  stdout_sha256:Digest::SHA256.file(stdout).hexdigest,stderr_sha256:Digest::SHA256.file(stderr).hexdigest,
  executor_reply_use_sim_time_true:typed_true,
  acceptance_PASS_claimed:false}
File.open(File.join(directory,label+'-armed.command.json'),File::WRONLY|File::CREAT|File::EXCL,0600){|f|f.puts JSON.pretty_generate(result)}
abort 'Actual use_sim_time=true executor parameter reply missing' unless typed_true
ARM
}
