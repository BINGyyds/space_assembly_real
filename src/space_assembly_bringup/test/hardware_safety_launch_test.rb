#!/usr/bin/env ruby

require 'minitest/autorun'
require 'rexml/document'
require 'rexml/xpath'

class HardwareSafetyLaunchTest < Minitest::Test
  PACKAGE_ROOT = File.expand_path('..', __dir__)

  def test_registered_with_catkin_ctest
    cmake = File.read(File.join(PACKAGE_ROOT, 'CMakeLists.txt'))
    assert_includes(cmake, 'hardware_safety_launch_contract')
    assert_includes(cmake, 'test/hardware_safety_launch_test.rb')
  end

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

  def elements(document, xpath)
    REXML::XPath.match(document, xpath)
  end

  def nested_value(element, child_name, attribute)
    child = element&.elements&.to_a(child_name)&.first
    child&.attributes&.[](attribute)
  end

  def test_hardware_has_no_safety_bypass_or_legacy_load_file
    document = launch_document('hardware.launch')

    refute(direct_arg(document, 'set_franka_load'),
           'approved load/collision application must not be bypassable')
    legacy_load = direct_arg(document, 'franka_load_config')
    refute_nil(legacy_load, 'explicit legacy migration input is missing')
    assert_equal('', legacy_load.attributes['default'],
                 'legacy load input must never be active by default')
    %w[collision_profile collision_config_ns interface_namespace].each do |name|
      refute_nil(direct_arg(document, name), "missing #{name} arg")
    end

    node = elements(document, "//node[@type='set_franka_load']").first
    refute_nil(node)
    assert_equal('true', node.attributes['required'])
    assert_nil(node.attributes['if'])
    assert_nil(node.attributes['unless'])

    parameters = node.elements.to_a('param').to_h do |parameter|
      [parameter.attributes['name'], parameter.attributes['value']]
    end
    assert_equal('$(arg robot_config_ns)', parameters['robot_config_ns'])
    assert_equal('$(arg collision_config_ns)', parameters['collision_config_ns'])
    assert_equal('$(arg interface_namespace)', parameters['interface_namespace'])
    assert_equal(
      '/space_assembly/legacy/franka_load_config/set_franka_load',
      parameters['legacy_franka_load_config_ns']
    )

    legacy_rosparam = elements(document, '//rosparam').find do |element|
      element.attributes['file'] == '$(arg franka_load_config)'
    end
    refute_nil(legacy_rosparam)
    assert_equal("$(eval arg('franka_load_config') != '')",
                 legacy_rosparam.attributes['if'])
    assert_equal('/space_assembly/legacy/franka_load_config',
                 legacy_rosparam.attributes['ns'])

    xml = File.read(File.join(PACKAGE_ROOT, 'launch/hardware.launch'))
    refute_includes(xml, 'franka_load.yaml')
    refute_includes(xml, 'set_franka_load/controller')
    refute_includes(xml, 'collision_behavior/configure')
  end

  def test_hardware_and_control_load_the_same_collision_selection
    hardware = launch_document('hardware.launch')
    control = launch_document('control_stack.launch')

    [hardware, control].each do |document|
      loader = elements(document, '//include').find do |element|
        element.attributes['file'].to_s.end_with?('/load_control_profiles.launch')
      end
      refute_nil(loader, 'canonical control-profile loader is missing')
      collision_arg = loader.elements.to_a('arg').find do |argument|
        argument.attributes['name'] == 'collision_profile'
      end
      assert_equal('$(arg validated_collision_profile)',
                   collision_arg&.attributes&.[]('value'))
    end

    controller_parameter = elements(control, '//param').find do |parameter|
      parameter.attributes['name'] ==
        'space_assembly_controller/collision_config_ns'
    end
    assert_equal('$(arg collision_config_ns)',
                 controller_parameter&.attributes&.[]('value'))

    spawner = elements(control,
                       "//node[@pkg='controller_manager'][@type='spawner']").first
    refute_nil(spawner, 'controller_manager remains the only controller starter')
  end
end
