require 'json'
log,seconds,kind,token,frames=ARGV;deadline=Process.clock_gettime(Process::CLOCK_MONOTONIC)+Float(seconds)
loop do
 record=JSON.parse(File.read(token));x=File.read('/proc/'+record.fetch('pid').to_s+'/stat').split(') ',2).last.split
 abort 'Collector exited before arming' unless x[19]==record.fetch('start_ticks')&&!%w[Z X].include?(x[0])
 text=File.file?(log) ? File.read(log):''
 good=case kind
 when 'bag'; %w[/clock /odom /scan /tf /tf_static /map /amcl_pose /cmd_vel /people/detections /rgbd_camera/image /rgbd_camera/depth_image /rgbd_camera/camera_info].all?{|t|text.include?("Subscribed to topic '#{t}'")}
 when 'native';text.include?('Capture ready: clock progressing and valid native turtlebot4 received.')
 when 'camera';text.include?('Source-image recorder armed;')&&File.file?(frames)&&File.size(frames)>0
 end
 break if good
 abort 'Collector arming deadline expired' if Process.clock_gettime(Process::CLOCK_MONOTONIC)>=deadline
 sleep 0.2
end
