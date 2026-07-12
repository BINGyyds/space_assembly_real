#!/usr/bin/env ruby

require 'minitest/autorun'
require 'rexml/document'
require 'rexml/xpath'
require 'yaml'

class RobotProfileConsumersTest < Minitest::Test
  PACKAGE_ROOT = File.expand_path('..', __dir__)
  PACKAGES_ROOT = File.expand_path('..', PACKAGE_ROOT)
  ROBOT_CONFIG_ARG = '$(arg robot_config_ns)'
  STANDALONE_ENTRYPOINTS = {
    'reset_home.launch' => 'reset_home',
    'ft_sensor_raw_publisher.launch' => 'ft_sensor_raw_publisher',
    'ft_sensor_calibration.launch' => 'ft_sensor_calibrator',
    'ft_sensor_contact_wrench_publisher.launch' => 'ft_sensor_contact_wrench_publisher',
    'ft_sensor_joint_pose_calibration.launch' => 'ft_sensor_joint_pose_calibrator',
    'experiment_recording.launch' => 'experiment_recorder',
    'trajectory_tracking_recording.launch' => 'trajectory_tracking_recorder'
  }.freeze
  LEGACY_YAML_CONTRACTS = {
    'config/controller.yaml' => {
      forbidden: [
        %w[space_assembly_controller hardware],
        %w[space_assembly_controller controller homepos],
        %w[space_assembly_controller tcp],
        %w[space_assembly_controller controller trajectory_topic],
        %w[space_assembly_controller controller status_topic],
        %w[space_assembly_controller controller cancel_topic],
        %w[space_assembly_controller diagnostics topic]
      ],
      required: [
        %w[space_assembly_controller type],
        %w[space_assembly_controller controller command_timeout],
        %w[space_assembly_controller controller status_publish_rate],
        %w[space_assembly_controller controller no_reference_joint_stiffness],
        %w[space_assembly_controller controller no_reference_joint_damping],
        %w[space_assembly_controller external_wrench_feedback enabled],
        %w[space_assembly_controller diagnostics enabled],
        %w[space_assembly_controller diagnostics publish_rate],
        %w[space_assembly_controller safety absolute_torque_limit],
        %w[space_assembly_controller safety max_torque_rate],
        %w[space_assembly_controller safety max_position_error],
        %w[space_assembly_controller safety max_orientation_error]
      ]
    },
    'config/planner.yaml' => {
      forbidden: [%w[frames], %w[tcp], %w[topics]],
      required: [
        %w[planner backend], %w[planner default_profile],
        %w[planner trajectory_dt], %w[planner trajectory_start_delay],
        %w[planner hold_command_duration], %w[planner hold_last_point],
        %w[planner default_segment_durations], %w[command_sender mode],
        %w[command_sender target_type], %w[profiles]
      ]
    },
    'config/reset_home.yaml' => {
      forbidden: [%w[reset_home motion home_joint_position]],
      required: [%w[reset_home motion speed_factor]]
    },
    'config/ft_sensor_calibration.yaml' => {
      forbidden: [
        %w[ft_sensor_calibrator frames output_frame_id],
        %w[ft_sensor_calibrator frames tcp],
        %w[ft_sensor_calibrator frames sensor],
        %w[ft_sensor_calibrator gravity],
        %w[ft_sensor_contact_wrench_publisher frames output_frame_id],
        %w[ft_sensor_contact_wrench_publisher frames tcp],
        %w[ft_sensor_contact_wrench_publisher frames sensor],
        %w[ft_sensor_contact_wrench_publisher gravity],
        %w[ft_sensor_contact_wrench_publisher calibration],
        %w[ft_sensor_calibrator topics],
        %w[ft_sensor_contact_wrench_publisher topics],
        %w[ft_sensor_contact_wrench_publisher publisher publish_rate],
        %w[ft_sensor_contact_wrench_publisher publisher filter_alpha]
      ],
      required: [
        %w[ft_sensor_calibrator operation mode],
        %w[ft_sensor_calibrator sampling sample_count],
        %w[ft_sensor_calibrator sampling sample_rate],
        %w[ft_sensor_calibrator outputs calibration_path],
        %w[ft_sensor_calibrator outputs samples_csv_path],
        %w[ft_sensor_contact_wrench_publisher publisher filter_cutoff_hz]
      ]
    },
    'config/ft_sensor_joint_pose_calibration.yaml' => {
      forbidden: [
        %w[ft_sensor_joint_pose_calibrator frames output_frame_id],
        %w[ft_sensor_joint_pose_calibrator frames tcp],
        %w[ft_sensor_joint_pose_calibrator frames sensor],
        %w[ft_sensor_joint_pose_calibrator gravity],
        %w[ft_sensor_joint_pose_calibrator topics]
      ],
      required: [
        %w[ft_sensor_joint_pose_calibrator motion speed_factor],
        %w[ft_sensor_joint_pose_calibrator motion joint_targets],
        %w[ft_sensor_joint_pose_calibrator sampling sample_count],
        %w[ft_sensor_joint_pose_calibrator sampling sample_rate],
        %w[ft_sensor_joint_pose_calibrator outputs calibration_path],
        %w[ft_sensor_joint_pose_calibrator outputs samples_csv_path]
      ]
    },
    'config/franka_load.yaml' => {
      forbidden: [%w[set_franka_load load]],
      required: [
        %w[set_franka_load service name],
        %w[set_franka_load service wait_timeout],
        %w[set_franka_load collision_behavior configure],
        %w[set_franka_load controller start]
      ]
    },
    'config/experiment_recording.yaml' => {
      forbidden: [%w[frames], %w[tcp], %w[topics]],
      required: [
        %w[contact_detector contact_on_threshold],
        %w[contact_detector contact_off_threshold],
        %w[contact_detector contact_on_duration],
        %w[contact_detector contact_off_duration], %w[recorder output_root],
        %w[recorder run_id], %w[recorder record_interval],
        %w[recorder write_header]
      ]
    },
    'config/trajectory_tracking_recording.yaml' => {
      forbidden: [%w[frames], %w[tcp], %w[topics]],
      required: [
        %w[recorder output_root], %w[recorder record_interval],
        %w[recorder post_record_duration], %w[recorder write_header]
      ]
    }
  }.freeze
  PRODUCTION_ROBOT_PROFILE_CONSUMERS = %w[
    space_assembly_control/src/controller.cpp
    space_assembly_runtime/src/nodes/cartesian_planner.cpp
    space_assembly_runtime/src/tools/reset_home.cpp
    space_assembly_runtime/src/tools/ft_sensor_joint_pose_calibrator.cpp
    space_assembly_runtime/src/nodes/experiment_recorder.cpp
    space_assembly_runtime/src/nodes/trajectory_tracking_recorder.cpp
    space_assembly_runtime/src/nodes/robot_profile_static_tf_publisher.cpp
    space_assembly_sensor/src/ft_sensor_calibrator.cpp
    space_assembly_sensor/src/ft_sensor_contact_wrench_publisher.cpp
    space_assembly_sensor/src/ft_sensor_raw_publisher.cpp
  ].freeze

  def launch_document(name)
    path = File.join(PACKAGE_ROOT, 'launch', name)
    assert(File.file?(path), "missing launch/#{name}")
    REXML::Document.new(File.read(path))
  end

  def direct_arg(document, name)
    document.root.elements.to_a('arg').find do |element|
      element.attributes['name'] == name
    end
  end

  def nested_arg(element, name)
    return nil unless element

    element.elements.to_a('arg').find do |child|
      child.attributes['name'] == name
    end
  end

  def elements(document, xpath)
    REXML::XPath.match(document, xpath)
  end

  def assert_contract(violations, heading)
    assert_empty(violations, "#{heading}:\n  - #{violations.join("\n  - ")}")
  end

  def load_yaml(relative_path)
    path = File.join(PACKAGE_ROOT, relative_path)
    assert(File.file?(path), "missing #{relative_path}")
    value = YAML.safe_load(File.read(path), aliases: false, filename: path)
    assert_kind_of(Hash, value, "#{relative_path} must contain a map")
    value
  end

  def yaml_path_present?(root, path)
    cursor = root
    path.each do |key|
      return false unless cursor.is_a?(Hash) && cursor.key?(key)

      cursor = cursor[key]
    end
    true
  end

  def assert_legacy_yaml_contract(relative_path, contract)
    value = load_yaml(relative_path)
    violations = []
    contract.fetch(:forbidden).each do |path|
      violations << "legacy #{path.join('/')} remains" if yaml_path_present?(value, path)
    end
    contract.fetch(:required).each do |path|
      violations << "runtime parameter #{path.join('/')} was removed" unless yaml_path_present?(value, path)
    end
    assert_contract(violations, "#{relative_path} robot-fact cleanup violations")
  end

  def assert_standalone_entrypoint_contract(launch_name, node_type)
    document = launch_document(launch_name)
    violations = []

    violations << 'missing robot_profile arg' if direct_arg(document, 'robot_profile').nil?

    robot_config_ns = direct_arg(document, 'robot_config_ns')
    if robot_config_ns.nil?
      violations << 'missing robot_config_ns arg'
    else
      default = robot_config_ns.attributes['default'].to_s
      violations << 'robot_config_ns default must be absolute' unless default.start_with?('/')
      violations << 'robot_config_ns default must derive from robot_profile' unless default.include?('$(arg robot_profile)')
    end

    loader = elements(document, '//include').find do |include_element|
      include_element.attributes['file'].to_s.end_with?('/load_robot_profile.launch')
    end
    if loader.nil?
      violations << 'missing load_robot_profile.launch include'
    else
      profile_arg = nested_arg(loader, 'profile_name')
      namespace_arg = nested_arg(loader, 'robot_config_ns')
      violations << 'loader profile_name must receive $(arg robot_profile)' unless profile_arg&.attributes&.[]('value') == '$(arg robot_profile)'
      violations << 'loader robot_config_ns must receive $(arg robot_config_ns)' unless namespace_arg&.attributes&.[]('value') == ROBOT_CONFIG_ARG
    end

    consumer = elements(document, "//node[@type='#{node_type}']").first
    if consumer.nil?
      violations << "missing #{node_type} node"
    else
      namespace_param = consumer.elements.to_a('param').find do |param|
        param.attributes['name'] == 'robot_config_ns'
      end
      violations << "#{node_type} must receive the shared robot_config_ns arg" unless namespace_param&.attributes&.[]('value') == ROBOT_CONFIG_ARG
    end

    if launch_name == 'ft_sensor_contact_wrench_publisher.launch'
      load_arg = direct_arg(document, 'load_robot_profile')
      if load_arg.nil?
        violations << 'contact launch must expose load_robot_profile arg'
      elsif load_arg.attributes['default'] != 'true'
        violations << 'contact load_robot_profile arg must default to true and allow false'
      end
      violations << 'contact robot-profile include must be conditional on load_robot_profile' unless loader&.attributes&.[]('if') == '$(arg load_robot_profile)'
    end

    if launch_name == 'ft_sensor_raw_publisher.launch'
      load_arg = direct_arg(document, 'load_robot_profile')
      violations << 'raw launch must expose load_robot_profile arg' if load_arg.nil?
      violations << 'raw launch profile include must be conditional' unless loader&.attributes&.[]('if') == '$(arg load_robot_profile)'
    end

    if %w[experiment_recording.launch trajectory_tracking_recording.launch].include?(launch_name)
      %w[robot arm_id].each do |unused_arg|
        violations << "unused #{unused_arg} launch arg remains" if direct_arg(document, unused_arg)
      end
    end

    assert_contract(violations, "#{launch_name} robot-profile contract violations")
  end

  def test_robot_profile_loader_validates_explicit_namespace_and_clears_it
    document = launch_document('load_robot_profile.launch')
    violations = []

    explicit_namespace = direct_arg(document, 'robot_config_ns')
    if explicit_namespace.nil?
      violations << 'missing explicit robot_config_ns arg'
    elsif explicit_namespace.attributes['default'].to_s.empty?
      violations << 'robot_config_ns must be an overridable arg with a canonical default'
    else
      default = explicit_namespace.attributes['default'].to_s
      violations << 'robot_config_ns default must use the validated root' unless default.include?('validated_profile_root_ns')
      violations << 'robot_config_ns default must use the validated profile name' unless default.include?('validated_profile_name')
    end

    validated_namespace = direct_arg(document, 'validated_robot_config_ns')
    if validated_namespace.nil?
      violations << 'missing validated_robot_config_ns arg'
    else
      expression = validated_namespace.attributes['value'].to_s
      {
        "arg('robot_config_ns')" => 'raw explicit namespace',
        "arg('validated_profile_root_ns')" => 'validated profile root',
        "arg('validated_profile_name')" => 'validated profile name',
        '==' => 'root/profile equality check',
        'else 1 / 0' => 'fail-closed validation branch'
      }.each do |token, detail|
        violations << "validated_robot_config_ns lacks #{detail}" unless expression.include?(token)
      end
    end

    clear_group = elements(document, "//group[@clear_params='true']").find do |group|
      group.elements.to_a('rosparam').any? do |rosparam|
        rosparam.attributes['command'] == 'load'
      end
    end
    if clear_group.nil?
      violations << 'missing clear_params group containing the profile load'
    elsif clear_group.attributes['ns'] != '$(arg validated_robot_config_ns)'
      violations << 'profile clear/load group must use validated_robot_config_ns'
    end

    assert_contract(violations, 'load_robot_profile.launch contract violations')
  end

  def test_control_stack_routes_one_robot_profile_to_all_canonical_consumers
    document = launch_document('control_stack.launch')
    violations = []

    robot_profile = direct_arg(document, 'robot_profile')
    violations << 'missing robot_profile arg' if robot_profile.nil?

    %w[robot arm_id].each do |unused_arg|
      violations << "unused #{unused_arg} launch arg remains" if direct_arg(document, unused_arg)
    end

    robot_config_ns = direct_arg(document, 'robot_config_ns')
    if robot_config_ns.nil?
      violations << 'missing robot_config_ns arg'
    else
      default = robot_config_ns.attributes['default'].to_s
      violations << 'robot_config_ns default must be absolute' unless default.start_with?('/')
      violations << 'robot_config_ns default must derive from robot_profile' unless default.include?('$(arg robot_profile)')
    end

    loader = elements(document, '//include').find do |include_element|
      include_element.attributes['file'].to_s.end_with?('/load_robot_profile.launch')
    end
    if loader.nil?
      violations << 'missing load_robot_profile.launch include'
    else
      profile_arg = nested_arg(loader, 'profile_name')
      namespace_arg = nested_arg(loader, 'robot_config_ns')
      violations << 'loader profile_name must receive $(arg robot_profile)' unless profile_arg&.attributes&.[]('value') == '$(arg robot_profile)'
      violations << 'loader robot_config_ns must receive $(arg robot_config_ns)' unless namespace_arg&.attributes&.[]('value') == ROBOT_CONFIG_ARG
    end

    controller_param = elements(document, '//param').find do |param|
      param.attributes['name'] == 'space_assembly_controller/robot_config_ns'
    end
    violations << 'controller must receive the shared robot_config_ns arg' unless controller_param&.attributes&.[]('value') == ROBOT_CONFIG_ARG

    planner = elements(document, "//node[@type='cartesian_planner']").first
    planner_param = planner&.elements&.to_a('param')&.find do |param|
      param.attributes['name'] == 'robot_config_ns'
    end
    violations << 'cartesian_planner must receive the shared robot_config_ns arg' unless planner_param&.attributes&.[]('value') == ROBOT_CONFIG_ARG

    static_publishers = elements(document, "//node[@type='robot_profile_static_tf_publisher']")
    if static_publishers.length != 1
      violations << "expected exactly one robot_profile_static_tf_publisher, found #{static_publishers.length}"
    else
      publisher = static_publishers.first
      violations << 'static publisher must come from space_assembly_runtime' unless publisher.attributes['pkg'] == 'space_assembly_runtime'
      violations << 'static publisher must not use literal args' unless publisher.attributes['args'].to_s.empty?
      violations << 'static publisher must honor publish_attachment_tf' unless publisher.attributes['if'] == '$(arg publish_attachment_tf)'
      publisher_param = publisher.elements.to_a('param').find do |param|
        param.attributes['name'] == 'robot_config_ns'
      end
      violations << 'static publisher must receive the shared robot_config_ns arg' unless publisher_param&.attributes&.[]('value') == ROBOT_CONFIG_ARG
    end

    contact_include = elements(document, '//include').find do |include_element|
      include_element.attributes['file'].to_s.end_with?('/ft_sensor_contact_wrench_publisher.launch')
    end
    if contact_include.nil?
      violations << 'missing contact-wrench publisher include'
    else
      {
        'robot_profile' => '$(arg robot_profile)',
        'robot_config_ns' => ROBOT_CONFIG_ARG,
        'load_robot_profile' => 'false'
      }.each do |name, expected|
        actual = nested_arg(contact_include, name)&.attributes&.[]('value')
        violations << "contact include #{name} must be #{expected}" unless actual == expected
      end
    end

    xml = File.read(File.join(PACKAGE_ROOT, 'launch/control_stack.launch'))
    violations << 'legacy pkg=tf publisher remains' unless elements(document, "//node[@pkg='tf']").empty?
    violations << 'legacy static_transform_publisher remains' if xml.include?('static_transform_publisher')
    publish_attachment_tf = direct_arg(document, 'publish_attachment_tf')
    if publish_attachment_tf.nil?
      violations << 'missing publish_attachment_tf runtime switch'
    elsif publish_attachment_tf.attributes['default'] != 'true'
      violations << 'publish_attachment_tf must default to true'
    end
    %w[tcp_parent_frame tcp_frame_id].each do |legacy_arg|
      violations << "legacy #{legacy_arg} arg remains" if direct_arg(document, legacy_arg)
    end
    violations << 'literal attachment transform remains' if xml.include?('0 0 0.107')

    assert_contract(violations, 'control_stack.launch robot-profile contract violations')
  end

  def test_hardware_routes_canonical_profile_to_set_load_once
    document = launch_document('hardware.launch')
    violations = []
    violations << 'missing robot_profile arg' unless direct_arg(document, 'robot_profile')
    violations << 'missing robot_config_ns arg' unless direct_arg(document, 'robot_config_ns')

    loader = elements(document, '//include').find do |element|
      element.attributes['file'].to_s.end_with?('/load_robot_profile.launch')
    end
    violations << 'hardware must conditionally load one robot profile' unless loader&.attributes&.[]('if') == '$(arg load_robot_profile)'

    node = elements(document, "//node[@type='set_franka_load']").first
    namespace = node&.elements&.to_a('param')&.find { |param| param.attributes['name'] == 'robot_config_ns' }
    violations << 'set_franka_load must receive robot_config_ns' unless namespace&.attributes&.[]('value') == ROBOT_CONFIG_ARG

    xml = File.read(File.join(PACKAGE_ROOT, 'launch/hardware.launch'))
    assert_equal(1, xml.scan('load_robot_profile.launch').length)
    assert_contract(violations, 'hardware.launch canonical-load contract violations')
  end

  def test_ft_launches_remove_raw_frame_override_and_share_loaded_namespace
    %w[control_stack.launch ft_sensor_contact_wrench_publisher.launch
       ft_sensor_joint_pose_calibration.launch].each do |name|
      document = launch_document(name)
      refute(direct_arg(document, 'raw_frame_id'), "#{name} must not expose raw_frame_id")
    end


    %w[ft_sensor_contact_wrench_publisher.launch
       ft_sensor_joint_pose_calibration.launch].each do |name|
      document = launch_document(name)
      raw = elements(document, '//include').find do |element|
        element.attributes['file'].to_s.end_with?('/ft_sensor_raw_publisher.launch')
      end
      refute_nil(raw, "#{name} must include the canonical raw publisher")
      assert_equal('$(arg robot_profile)',
                   nested_arg(raw, 'robot_profile')&.attributes&.[]('value'))
      assert_equal(ROBOT_CONFIG_ARG,
                   nested_arg(raw, 'robot_config_ns')&.attributes&.[]('value'))
      assert_equal('false',
                   nested_arg(raw, 'load_robot_profile')&.attributes&.[]('value'))
    end

    calibration = launch_document('ft_sensor_calibration.launch')
    hardware = elements(calibration, '//include').find do |element|
      element.attributes['file'].to_s.end_with?('/hardware.launch')
    end
    refute_nil(hardware)
    assert_equal('false', nested_arg(hardware, 'load_robot_profile')&.attributes&.[]('value'))
    assert_equal(ROBOT_CONFIG_ARG,
                 nested_arg(hardware, 'robot_config_ns')&.attributes&.[]('value'))
  end


  def test_calibration_launches_expose_one_time_sensor_identity_override
    {
      'ft_sensor_calibration.launch' => 'ft_sensor_calibrator',
      'ft_sensor_joint_pose_calibration.launch' => 'ft_sensor_joint_pose_calibrator'
    }.each do |name, type|
      document = launch_document(name)
      override = direct_arg(document, 'sensor_id_override')
      refute_nil(override, "#{name} must expose sensor_id_override")
      assert_equal('', override.attributes['default'].to_s)
      param = elements(document, '//param').find do |candidate|
        candidate.attributes['name'] ==
          "/space_assembly/overrides/#{type}/sensor_id_override"
      end
      assert_equal('$(arg sensor_id_override)', param&.attributes&.[]('value'))
      node = elements(document, "//node[@type='#{type}']").first
      override_ns = node&.elements&.to_a('param')&.find do |candidate|
        candidate.attributes['name'] == 'override_config_ns'
      end
      assert_equal("/space_assembly/overrides/#{type}",
                   override_ns&.attributes&.[]('value'))
    end
  end

  def test_bundled_ft_contact_filter_uses_the_physical_cutoff
    config = load_yaml('config/ft_sensor_calibration.yaml')
    publisher = config.dig('ft_sensor_contact_wrench_publisher', 'publisher')
    assert_kind_of(Hash, publisher)
    assert_equal(3.5514399210736487, publisher['filter_cutoff_hz'])
    refute(publisher.key?('filter_alpha'),
           'bundled FT contact filter must not retain dimensionless filter_alpha')
    refute(publisher.key?('publish_rate'),
           'source-driven FT contact output must not retain timer publish_rate')
  end

  STANDALONE_ENTRYPOINTS.each do |launch_name, node_type|
    test_name = launch_name.delete_suffix('.launch').gsub(/[^a-z0-9]+/, '_')
    define_method("test_#{test_name}_routes_robot_profile") do
      assert_standalone_entrypoint_contract(launch_name, node_type)
    end
  end

  LEGACY_YAML_CONTRACTS.each do |relative_path, contract|
    test_name = relative_path.sub(%r{\Aconfig/}, '').sub(/[.]yaml\z/, '')
                             .gsub(/[^a-z0-9]+/, '_')
    define_method("test_#{test_name}_removes_only_robot_facts") do
      assert_legacy_yaml_contract(relative_path, contract)
    end
  end

  def test_bringup_package_does_not_depend_on_legacy_tf
    path = File.join(PACKAGE_ROOT, 'package.xml')
    document = REXML::Document.new(File.read(path))
    exec_dependencies = elements(document, '/package/exec_depend').map do |element|
      element.text.to_s.strip
    end
    refute_includes(exec_dependencies, 'tf',
                    'space_assembly_bringup must not depend on legacy tf')
  end

  def test_planner_command_does_not_expose_unused_robot_identity
    document = launch_document('planner_command.launch')
    violations = %w[robot arm_id].each_with_object([]) do |unused_arg, result|
      result << "unused #{unused_arg} launch arg remains" if direct_arg(document, unused_arg)
    end
    assert_contract(violations,
                    'planner_command.launch unused robot-identity violations')
  end

  def test_production_robot_profile_consumers_do_not_call_deprecated_tcp_reader
    violations = []
    PRODUCTION_ROBOT_PROFILE_CONSUMERS.each do |relative_path|
      path = File.join(PACKAGES_ROOT, relative_path)
      if !File.file?(path)
        violations << "missing production consumer #{relative_path}"
      elsif File.read(path).match?(/readTcpFrameParameters\s*\(/)
        violations << "#{relative_path} calls deprecated readTcpFrameParameters"
      end
    end
    assert_contract(violations, 'production deprecated TCP reader violations')
  end
end
