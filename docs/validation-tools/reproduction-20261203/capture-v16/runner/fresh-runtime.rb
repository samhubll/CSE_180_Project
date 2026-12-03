# Same closure/startup predicates as v13, with explicit historical/current CIDs.
require_relative 'basic-context'
module FreshRuntime
  HISTORICAL='a956b5b745fc4079ee8ecf06d872eee29fac03e8632177790c157c422a8de31a'.freeze
  def self.dead!(pid,start)
    begin
      s=File.read('/proc/'+pid.to_s+'/stat').split(') ',2).last.split
      raise 'Prior exact owned process remains alive' if s[19]==start.to_s&&!%w[Z X].include?(s[0])
    rescue Errno::ENOENT
    end
  end
  def self.owner_closed!(directory)
    raise 'Prior owner terminal/zero-survivor receipt missing' unless File.file?(directory+'/final.exit')&&File.read(directory+'/live-survivor-count').strip=='0'
    pid,start=File.read(directory+'/session.ready').split;dead!(pid,start)
  end
  def self.historical_nw!(h,current)
    raise 'Historical and current identities must remain distinct' unless current!=HISTORICAL
    BasicContext.terminal!(h,HISTORICAL)
    raise 'Old NW failure was relabelled/repaired' unless h['status']=='failed'&&h.dig('cleanup','nav2_parameters_restored')==false
    true
  end
  def self.no_writers!(directory)
    selected=Dir.glob(directory+'/**/*').select{|p|File.file?(p)}.to_h{|p|s=File.stat(p);[[s.dev,s.ino],p]}
    Dir.glob('/proc/[0-9]*/fd/*').each do |fd|
      begin
        s=File.stat(fd);next unless selected.key?([s.dev,s.ino])
        flags=File.read(fd.sub('/fd/','/fdinfo/')).lines.find{|l|l.start_with?('flags:')}.split.last.to_i(8)
        raise 'Prior selected evidence still writable' unless flags&3==0
      rescue Errno::ENOENT,Errno::ESRCH,Errno::EACCES
      end
    end
  end
  def self.verify!(review,current,world,context)
    raise 'Current NEW world/source review differs' unless review['source_identity']==current&&review['world_root']==world&&File.read(world+'/source-identity.txt').strip==current
    raise 'Wrong historical identity declaration' unless context['historical_parent_source_identity']==HISTORICAL
    worlds=context.fetch('historical_world_roots')
    raise 'Most recent continuing parent world closure absent' unless worlds.include?('/tmp/cse180-validation/20261203-a956-resumed-world-01')&&!worlds.include?(world)
    paths=[]
    worlds.each do |old|
      raise 'Old world source was relabelled current' unless File.read(old+'/source-identity.txt').strip==HISTORICAL
      owner_closed!(old+'/warehouse');d=JSON.parse(File.read(old+'/detector-owner/detector-process.json'));dead!(d['pid'],d['start_ticks'])
      raise 'Old detector terminal receipt missing' unless File.file?(old+'/detector-owner/detector.exit')
      paths+=%w[source-identity.txt warehouse/final.exit warehouse/live-survivor-count warehouse/session.ready detector-owner/detector.exit detector-owner/detector-process.json].map{|n|old+'/'+n}
    end
    nw=context.fetch('prior_NW_run_directory');h=JSON.parse(File.read(nw+'/hold.json'));historical_nw!(h,current)
    owner_closed!(nw+'/driver-owner')
    raise 'Historical NW driver exit mismatch' unless File.read(nw+'/driver.exit').strip==File.read(nw+'/driver-owner/final.exit').strip
    Dir.glob(nw+'/*.token.json').each{|p|t=JSON.parse(File.read(p));dead!(t['pid'],t['start_ticks']);paths<<p}
    no_writers!(nw)
    paths+=%w[hold.json driver.exit driver-owner/final.exit driver-owner/live-survivor-count driver-owner/session.ready].map{|n|nw+'/'+n}
    prior=context.fetch('historical_cancelled_full_run');m=JSON.parse(File.read(prior+'/mission.json'))
    raise 'Cancelled full failure was lost/relabelled' unless m['source_identity']==HISTORICAL&&m['mode']=='full'&&m['status']=='cancelled'&&m['views_completed']<m['views_required']
    owner_closed!(prior+'-driver-owner')
    raise 'Historical cancelled full driver differs' unless File.read(prior+'/driver.exit').strip==File.read(prior+'-driver-owner/final.exit').strip
    jobs=JSON.parse(File.read(prior+'/driver-job-exits.json'));raise 'Prior full capture owner receipts missing' unless %w[mission native camera bag cohort stopped-odom].all?{|n|jobs.key?(n)}
    jobs.each_value do |j|
      raise 'Historical full collector survivors remain' unless j['live_survivors']==0&&!j['owner_still_verified_alive']
      dead!(j.fetch('owner_pid'),j.fetch('owner_start_ticks'))
    end
    no_writers!(prior)
    paths+=%w[mission.json driver.exit driver-job-exits.json].map{|n|prior+'/'+n}
    paths+=%w[final.exit live-survivor-count session.ready].map{|n|prior+'-driver-owner/'+n}
    pin=lambda{|row|IndependentFullDefault.pin!(row)}
    scene=JSON.parse(File.read(pin.call(review.fetch('fresh_defaults_review'))));BasicContext.defaults!(scene,current)
    raise 'New scene not from new clock epoch' unless scene['world_root']==world&&scene['new_clock_epoch_requires_separate_time_context']==true
    scene.fetch('evidence').each{|row|pin.call(row)}
    init=JSON.parse(File.read(pin.call(review.fetch('fresh_seven_initialization'))))
    raise 'New initialization is not actual current source defaults' unless init['source_identity']==current&&init['world_root']==world&&init['all_seven_fresh_initialized_to_source_defaults']==true&&init['old_NW_restoration_still_failed']==true
    dump=YAML.safe_load(File.read(pin.call(init.fetch('controller_dump'))))
    flatten=lambda{|h,prefix=''|h.each_with_object({}){|(k,v),out|name=prefix.empty? ? k : prefix+'.'+k;v.is_a?(Hash) ? out.merge!(flatten.call(v,name)) : out[name]=v}}
    params=flatten.call(dump.values.first.fetch('ros__parameters'));checks=init.fetch('checks')
    raise 'Actual fresh seven source-default values differ' unless checks.keys.sort==IndependentFullDefault::PARAMS.keys.sort&&IndependentFullDefault::PARAMS.all? do |key,value|
      row=checks.fetch(key);row['matches']==true&&row['actual']==value&&row['expected']==value&&params[key]==value
    end
    src=init.fetch('source_yaml');source=File.expand_path(src['path'],PROJECT)
    raise 'Current source default YAML differs' unless checksum(source)==src['sha256']
    health=JSON.parse(File.read(pin.call(review.fetch('fresh_stationary_health_review'))))
    raise 'Actual current stationary A4 health absent' unless health['source_identity']==current&&health['world_root']==world&&health['A4_all_six_conditions_true_after_legitimate_laser_updates']==true&&health['no_truth_pose_or_motion_goals_supplied']==true
    health.fetch('inputs').each{|row|pin.call(row)}
    owner_closed!(world+'/preflight-perception')
    stop_path=pin.call(review.fetch('current_stop_receipt'))
    raise 'Stopped proof is not from new world after startup' unless stop_path.start_with?(world+'/')&&File.mtime(stop_path)>=File.mtime(world+'/warehouse/session.ready')
    IndependentFullDefault.stop!(JSON.parse(File.read(stop_path)),current) # Fresh epoch, no historical sim-time comparison.
    paths
  end
end
