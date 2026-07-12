#!/usr/bin/env ruby

require 'minitest/autorun'
require 'rexml/document'
require 'rexml/xpath'
require 'yaml'

class PublicInterfaceContractTest < Minitest::Test
  PACKAGE_ROOT = File.expand_path('..', __dir__)
  INTERFACE_NAMESPACE = '$(arg interface_namespace)'
  FRANKA_STATE_TOPIC = '$(arg franka_state_topic)'

  INTERFACE_LAUNCHES = %w[
    control_stack.launch
    planner_command.launch
    experiment_recording.launch
    trajectory_tracking_recording.launch
    ft_sensor_raw_publisher.launch
    ft_sensor_contact_wrench_publisher.launch
    ft_sensor_calibration.launch
    ft_sensor_joint_pose_calibration.launch
  ].freeze

  INTERFACE_NODES = {
    'control_stack.launch' => %w[controller_watchdog cartesian_planner],
    'planner_command.launch' => %w[planner_command_sender],
    'experiment_recording.launch' => %w[contact_detector experiment_recorder],
    'trajectory_tracking_recording.launch' => %w[trajectory_tracking_recorder],
    'ft_sensor_raw_publisher.launch' => %w[ft_sensor_raw_publisher],
    'ft_sensor_contact_wrench_publisher.launch' =>
      %w[ft_sensor_contact_wrench_publisher],
    'ft_sensor_calibration.launch' => %w[ft_sensor_calibrator],
    'ft_sensor_joint_pose_calibration.launch' =>
      %w[ft_sensor_joint_pose_calibrator]
  }.freeze

  STATE_NODES = {
    'control_stack.launch' => 'cartesian_planner',
    'experiment_recording.launch' => 'experiment_recorder',
    'trajectory_tracking_recording.launch' => 'trajectory_tracking_recorder',
    'ft_sensor_contact_wrench_publisher.launch' =>
      'ft_sensor_contact_wrench_publisher',
    'ft_sensor_calibration.launch' => 'ft_sensor_calibrator'
  }.freeze

  NO_STATE_LAUNCHES = %w[
    planner_command.launch
    ft_sensor_raw_publisher.launch
    ft_sensor_joint_pose_calibration.launch
  ].freeze

  TOPIC_FREE_YAMLS = %w[
    config/controller.yaml
    config/planner.yaml
    config/experiment_recording.yaml
    config/trajectory_tracking_recording.yaml
    config/ft_sensor_calibration.yaml
    config/ft_sensor_joint_pose_calibration.yaml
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

  def nodes(document, type)
    REXML::XPath.match(document, "//node[@type='#{type}']")
  end

  def node_param(node, name)
    node.elements.to_a('param').find do |element|
      element.attributes['name'] == name
    end
  end

  def nested_arg(element, name)
    element.elements.to_a('arg').find do |child|
      child.attributes['name'] == name
    end
  end

  def include_ending(document, suffix)
    REXML::XPath.match(document, '//include').find do |element|
      element.attributes['file'].to_s.end_with?(suffix)
    end
  end

  def assert_interface_arg(document, launch_name)
    argument = direct_arg(document, 'interface_namespace')
    refute_nil(argument, "#{launch_name} must expose interface_namespace")
    assert_equal('/space_assembly', argument.attributes['default'],
                 "#{launch_name} interface_namespace default")
  end

  def test_every_business_entrypoint_propagates_one_interface_namespace
    INTERFACE_LAUNCHES.each do |launch_name|
      document = launch_document(launch_name)
      assert_interface_arg(document, launch_name)
      assert_nil(direct_arg(document, 'raw_wrench_topic'),
                 "#{launch_name} must not expose raw_wrench_topic")
      assert_nil(direct_arg(document, 'controller_status_topic'),
                 "#{launch_name} must not expose controller_status_topic")
      forbidden_params = REXML::XPath.match(document, '//param').map do |element|
        element.attributes['name'].to_s
      end.select do |name|
        name.start_with?('topics/') ||
          %w[raw_wrench_topic status_topic controller/name
             controller/manager_ns].include?(name)
      end
      assert_empty(forbidden_params,
                   "#{launch_name} retains private topic/nested manager params")

      INTERFACE_NODES.fetch(launch_name).each do |type|
        matching_nodes = nodes(document, type)
        assert_equal(1, matching_nodes.length,
                     "#{launch_name} must contain exactly one #{type}")
        parameter = node_param(matching_nodes.first, 'interface_namespace')
        refute_nil(parameter,
                   "#{launch_name} #{type} must receive interface_namespace")
        assert_equal(INTERFACE_NAMESPACE, parameter.attributes['value'])
      end
    end
  end

  def test_only_real_franka_state_entrypoints_expose_and_remap_state
    STATE_NODES.each do |launch_name, type|
      document = launch_document(launch_name)
      argument = direct_arg(document, 'franka_state_topic')
      refute_nil(argument, "#{launch_name} must expose franka_state_topic")
      assert_equal('/franka_state_controller/franka_states',
                   argument.attributes['default'])

      node = nodes(document, type).first
      remaps = node.elements.to_a('remap').select do |element|
        element.attributes['from'] == 'franka_states'
      end
      assert_equal(1, remaps.length,
                   "#{launch_name} #{type} needs one local state remap")
      assert_equal(FRANKA_STATE_TOPIC, remaps.first.attributes['to'])
    end

    NO_STATE_LAUNCHES.each do |launch_name|
      document = launch_document(launch_name)
      assert_nil(direct_arg(document, 'franka_state_topic'),
                 "#{launch_name} must not expose a ROS state topic")
      assert_empty(REXML::XPath.match(document, "//remap[@from='franka_states']"))
    end
  end

  def test_nested_sensor_launches_forward_interface_and_state_exactly
    contact = launch_document('ft_sensor_contact_wrench_publisher.launch')
    raw = include_ending(contact, '/ft_sensor_raw_publisher.launch')
    refute_nil(raw)
    assert_equal(INTERFACE_NAMESPACE,
                 nested_arg(raw, 'interface_namespace')&.attributes&.[]('value'))

    joint = launch_document('ft_sensor_joint_pose_calibration.launch')
    raw = include_ending(joint, '/ft_sensor_raw_publisher.launch')
    refute_nil(raw)
    assert_equal(INTERFACE_NAMESPACE,
                 nested_arg(raw, 'interface_namespace')&.attributes&.[]('value'))
    assert_nil(nested_arg(raw, 'franka_state_topic'))

    control = launch_document('control_stack.launch')
    contact_include =
      include_ending(control, '/ft_sensor_contact_wrench_publisher.launch')
    refute_nil(contact_include)
    assert_equal(INTERFACE_NAMESPACE,
                 nested_arg(contact_include, 'interface_namespace')
                   &.attributes&.[]('value'))
    assert_equal(FRANKA_STATE_TOPIC,
                 nested_arg(contact_include, 'franka_state_topic')
                   &.attributes&.[]('value'))
  end

  def test_control_stack_binds_fixed_controller_identity_watchdog_and_spawner
    document = launch_document('control_stack.launch')
    assert_nil(direct_arg(document, 'controller_name'),
               'control_stack controller identity is fixed by controller.yaml')

    controller_interface = REXML::XPath.match(document, '//param').find do |param|
      param.attributes['name'] == 'space_assembly_controller/interface_namespace'
    end
    refute_nil(controller_interface)
    assert_equal(INTERFACE_NAMESPACE, controller_interface.attributes['value'])

    watchdog = nodes(document, 'controller_watchdog').first
    {
      'interface_namespace' => INTERFACE_NAMESPACE,
      'controller_name' => 'space_assembly_controller',
      'controller_manager_ns' => '$(arg controller_manager_ns)'
    }.each do |name, expected|
      assert_equal(expected, node_param(watchdog, name)&.attributes&.[]('value'))
    end

    spawner = nodes(document, 'spawner').first
    refute_nil(spawner)
    assert_equal('space_assembly_controller', spawner.attributes['args'])
    refute_includes(spawner.attributes['args'].to_s, '--namespace')
    assert_equal(3, spawner.elements.to_a('remap').length,
                 'spawner must contain only the three manager-service remaps')
    %w[load_controller switch_controller unload_controller].each do |service|
      remap = spawner.elements.to_a('remap').find do |element|
        element.attributes['from'] == "controller_manager/#{service}"
      end
      refute_nil(remap, "spawner must remap #{service}")
      assert_equal("$(arg controller_manager_ns)/#{service}",
                   remap.attributes['to'])
    end
  end

  def test_planner_command_uses_flat_deployment_parameters
    document = launch_document('planner_command.launch')
    assert_nil(direct_arg(document, 'controller_wait_timeout'),
               'controller wait timeout stays an internal default')
    node = nodes(document, 'planner_command_sender').first
    assert_equal(INTERFACE_NAMESPACE,
                 node_param(node, 'interface_namespace')&.attributes&.[]('value'))
    assert_nil(node_param(node, 'controller_name'))
    assert_nil(node_param(node, 'controller_manager_ns'))
    {
      'controller_name' => '$(arg controller_name)',
      'controller_manager_ns' => '$(arg controller_manager_ns)'
    }.each do |name, expected|
      override = REXML::XPath.match(document, '//param').find do |parameter|
        parameter.attributes['name'] ==
          "/space_assembly/overrides/planner_command_sender/#{name}"
      end
      assert_equal(expected, override&.attributes&.[]('value'))
    end
    assert_nil(node_param(node, 'controller/name'))
    assert_nil(node_param(node, 'controller/manager_ns'))
    assert_nil(node_param(node, 'controller_wait_timeout'))
  end

  def test_migrated_yaml_contains_no_business_topic_blocks
    TOPIC_FREE_YAMLS.each do |relative_path|
      path = File.join(PACKAGE_ROOT, relative_path)
      value = YAML.safe_load(File.read(path), aliases: false, filename: path)
      assert_no_topics_key(value, relative_path)
    end
  end

  def assert_no_topics_key(value, path)
    case value
    when Hash
      refute(value.key?('topics'), "#{path}/topics block remains")
      value.each do |name, child|
        assert_no_topics_key(child, "#{path}/#{name}")
      end
    when Array
      value.each_with_index do |child, index|
        assert_no_topics_key(child, "#{path}[#{index}]")
      end
    end
  end

  def test_connectivity_rostest_declares_message_dependency_and_real_graph_io
    cmake = File.read(File.join(PACKAGE_ROOT, 'CMakeLists.txt'))
    package = REXML::Document.new(
      File.read(File.join(PACKAGE_ROOT, 'package.xml'))
    )
    source = File.read(File.join(PACKAGE_ROOT,
                                 'test/interface_namespace_test.cpp'))

    assert_match(/find_package\s*\([^)]*std_msgs/m, cmake)
    assert_includes(cmake, 'test/public_interface_contract_test.rb')
    test_dependencies = REXML::XPath.match(package, '/package/test_depend')
                                      .map { |element| element.text.to_s.strip }
    assert_includes(test_dependencies, 'std_msgs')
    assert_includes(source, '#include <std_msgs/Empty.h>')
    assert_match(/subscribe\s*<\s*std_msgs::Empty\s*>/m, source)
    assert_match(/advertise\s*<\s*std_msgs::Empty\s*>/m, source)
    assert_includes(source, 'getNumSubscribers')
    assert_match(/planner_publisher[.]publish/m, source)
  end
end
