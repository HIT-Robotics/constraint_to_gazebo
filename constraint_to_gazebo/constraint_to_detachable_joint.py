import logging
from lxml import etree
from .helper import getOrigin, getAxis

def createDetachableJoint(constraint:etree.Element, model_name:str)->etree.Element:
    """
    Create a detachable joint for a constraint.
    Args:
        constraint: The constraint to create a detachable joint for
        model_name: The name of the model
    Returns:
        The detachable joint
    """
    # add gazebo element
    gazebo = etree.Element("gazebo")
    # create detachable joint plugin element and set values
    detachable_joint = etree.Element("plugin")
    detachable_joint.set('name', 'gz::sim::systems::DetachableJoint')
    detachable_joint.set('filename', 'libgz-sim-detachable-joint-system.so')
    # add parent link, child link and child model elements and set values
    parent_element = etree.Element("parent_link")
    parent_element.text = f'{constraint.get("name")}_parent'
    child_element = etree.Element("child_link")
    child_element.text = f'{constraint.get("name")}_child'
    child_model_element = etree.Element("child_model")
    child_model_element.text = model_name
    # append parent link, child link and child model elements to detachable joint
    detachable_joint.append(parent_element)
    detachable_joint.append(child_element)
    detachable_joint.append(child_model_element)
    # append detachable joint to gazebo
    gazebo.append(detachable_joint)
    return gazebo


def createLink(name:str)->etree.Element:
    """
    create a link with the given name
    Args:
        name: The name of the link
    Returns:
        The link element
    """
    link = etree.Element('link')
    link.set('name', name)
    return link

def createParentLink(name:str)->etree.Element:
    """
    create a parent link with the given name
    Args:
        name: The name of the parent link
    Returns:
        The parent link element
    """
    link = etree.Element('parent')
    link.set('link', name)
    return link

def createChildLink(name:str)->etree.Element:
    """
    Create a child link with the given name
    Args:
        name: The name of the child link
    Returns:
        The child link element
    """
    link = etree.Element('child')
    link.set('link', name)
    return link

def createOrigin(xyz:str, rpy:str)->etree.Element:
    """
    Create an origin with the given xyz and rpy
    Args:
        xyz: The xyz coordinates
        rpy: The rpy coordinates
    Returns:
        The origin element
    """
    origin = etree.Element('origin')
    origin.set('rpy', rpy)
    origin.set('xyz', xyz)
    return origin

def createAxis(xyz:str)->etree.Element:
    """
    Create an axis with the given xyz
    Args:
        xyz: The xyz coordinates
    Returns:
        The axis element
    """
    axis = etree.Element('axis')
    axis.set('xyz', xyz)
    return axis    

def createPreserveFixedJoints(links:tuple)->tuple:
    """
    Create preserve fixed joints to prevent them from being removed by gazebo optimization.
    Args:
        links: A tuple of links
    Returns:
        A tuple of preserve fixed joints
    """
    # create empty list for all preserved links
    preserve_links = []
    for link in links:
        # create a gazebo element and set reference to a link
        preserve_link = etree.Element('gazebo')
        preserve_link.set('reference', link)
        # create a preserve fixed joint element and set value to true
        preserve_fixed_joint = etree.Element('preserveFixedJoint')
        preserve_fixed_joint.text = 'true'
        # append preserve fixed joint element to gazebo element
        preserve_link.append(preserve_fixed_joint)
        # append gazebo element to preserve links
        preserve_links.append(preserve_link)
    return tuple(preserve_links)


def createFixedJoint(name:str, parent:str, child:str, xyz:str|None, rpy:str|None)->etree.Element:
    """
    Create a fixed joint with the given name, parent, child, xyz and rpy
    Args:
        name: The name of the joint
        parent: The parent link
        child: The child link
        xyz: The xyz coordinates
        rpy: The rpy coordinates
    Returns:
        The fixed joint element
    """
    # set origin if none is given
    if rpy is None:
        rpy = "0 0 0"
    if xyz is None:
        xyz = "0 0 0"
    # create joint and set values
    joint = etree.Element('joint')
    joint.set('name', name)
    joint.set('type', 'fixed')
    # append parent link, child link and origin elements to joint
    joint.append(createParentLink(parent))
    joint.append(createChildLink(child))
    joint.append(createOrigin(xyz, rpy))
    return joint


def createContinuousJoint(name:str, parent:str, child:str, xyz:str|None, rpy:str|None, axis:str|None)->etree.Element:
    """
    Create a continuous joint with the given name, parent, child, xyz, rpy and axis
    Args:
        name: The name of the joint
        parent: The parent link
        child: The child link
        xyz: The xyz coordinates
        rpy: The rpy coordinates
        axis: The axis of rotation
    Returns:
        The continuous joint element
    """
    # set origin and axis if none is given
    if rpy is None:
        rpy = "0 0 0"
    if xyz is None:
        xyz = "0 0 0"
    if axis is None:
        axis = "0 0 1"
    #create joint element and set values
    joint = etree.Element('joint')
    joint.set('name', name)
    joint.set('type', 'continuous')
    # append parent link, child link, origin and axis elements to joint
    joint.append(createParentLink(parent))
    joint.append(createChildLink(child))
    joint.append(createOrigin(xyz, rpy))
    joint.append(createAxis(axis))
    return joint


def createPrismaticJoint(name:str, parent:str, child:str, xyz:str|None, rpy:str|None, axis:str|None)->etree.Element:
    """
    Create a prismatic joint with the given name, parent, child, xyz, rpy and axis
    Args:
        name: The name of the joint
        parent: The parent link
        child: The child link
        xyz: The xyz coordinates
        rpy: The rpy coordinates
        axis: The axis of rotation
    Returns:
        The prismatic joint element
    """
    # set origin and axis if none is given
    if rpy is None:
        rpy = "0 0 0"
    if xyz is None:
        xyz = "0 0 0"
    if axis is None:
        axis = "0 0 1"
    #create joint element and set values
    joint = etree.Element('joint')
    joint.set('name', name)
    joint.set('type', 'prismatic')
    # append elements to joint
    joint.append(createParentLink(parent))
    joint.append(createChildLink(child))
    joint.append(createOrigin(xyz, rpy))
    joint.append(createAxis(axis))
    return joint


def createSphericalJoint(name:str, parent:str, child:str, xyz:str, rpy:str)->tuple:
    """
    Create a spherical joint with the given name, parent, child, xyz and rpy
    Args:
        name: The name of the joint
        parent: The parent link
        child: The child link
        xyz: The xyz coordinates
        rpy: The rpy coordinates
    Returns:
        A tuple of dummy links and joints
    """
    # create 2 dummy links
    dummy_1 = createLink(f'{name}_dummy_1')
    dummy_2 = createLink(f'{name}_dummy_2')
    # create 3 continuous joints
    joint1 = createContinuousJoint(f'{name}_x', parent, f'{name}_dummy_1', xyz, rpy, "1 0 0")
    joint2 = createContinuousJoint(f'{name}_y', f'{name}_dummy_1', f'{name}_dummy_2', None, None, "0 1 0")
    joint3 = createContinuousJoint(f'{name}_z', f'{name}_dummy_2', child, None, None, "0 0 1")
    # return dummy links and joints
    return dummy_1, dummy_2, joint1, joint2, joint3


def createFixedConstraint(constraint:etree.Element, model_name:str)->tuple:
    """
    Create a fixed constraint with the given constraint and model_name
    Args:
        constraint: The constraint element
        model_name: The name of the model
    Returns:
        A tuple of dummy links and joints
    """
    # create parent and child links
    parent_link = createLink(f'{constraint.get("name")}_parent')
    child_link = createLink(f'{constraint.get("name")}_child')

    p_xyz, p_rpy = getOrigin(constraint, 'parent_origin')
    c_xyz, c_rpy = getOrigin(constraint, 'child_origin')
    # create fixed joints
    parent_joint = createFixedJoint(f'{constraint.get("name")}_parent_joint',
                                    constraint.find('parent').get('link'),
                                    parent_link.get('name'),
                                    p_xyz,
                                    p_rpy)
    child_joint = createFixedJoint(f'{constraint.get("name")}_child_joint',
                                    constraint.find('child').get('link'),
                                    child_link.get('name'),
                                    c_xyz,
                                    c_rpy)
    # create detachable joint
    detachable_joint = createDetachableJoint(constraint, model_name)
    # create preserve fixed joints
    preserve_joints = createPreserveFixedJoints((parent_joint.get('name'), child_joint.get('name')))
    # return parent joint, parent link, child joint, child link, detachable joint and preserve tags
    return parent_joint, parent_link, child_joint, child_link, detachable_joint, *preserve_joints


def createSphericalConstraint(constraint:etree.Element, model_name:str)->tuple:
    """
    Create a spherical constraint with the given constraint and model_name
    Args:
        constraint: The constraint element
        model_name: The name of the model
    Returns:
        A tuple of dummy links and joints
    """
    # create parent and child links
    parent_link: etree.Element = createLink(f'{constraint.get("name")}_parent')
    child_link = createLink(f'{constraint.get("name")}_child')

    p_xyz, p_rpy = getOrigin(constraint, 'parent_origin')
    c_xyz, c_rpy = getOrigin(constraint, 'child_origin')
    # create parent joint
    parent_joint = createSphericalJoint(f'{constraint.get("name")}_parent_joint',
                                    constraint.find('parent').get('link'),
                                    parent_link.get('name'),
                                    p_xyz,
                                    p_rpy)
    # create child joint
    child_joint = createFixedJoint(f'{constraint.get("name")}_child_joint',
                                        constraint.find('child').get('link'),
                                        child_link.get('name'),
                                        c_xyz,
                                        c_rpy)
    # create detachable joint
    detachable_joint = createDetachableJoint(constraint, model_name)
    # create preserve fixed joints
    preserve_parent = createPreserveFixedJoints((child_joint.get('name'),))
    # return parent joint, parent link, child joint, child link and detachable joint
    return *parent_joint, parent_link, child_joint, child_link, detachable_joint, *preserve_parent


def createRevoluteConstraint(constraint:etree.Element, model_name:str)->tuple:
    """
    Create a revolute constraint with the given constraint and model_name
    Args:
        constraint: The constraint element
        model_name: The name of the model
    Returns:
        A tuple of dummy links and joints
    """
    # create parent and child links
    parent_link = createLink(f'{constraint.get("name")}_parent')
    child_link = createLink(f'{constraint.get("name")}_child')

    p_xyz, p_rpy = getOrigin(constraint, 'parent_origin')
    c_xyz, c_rpy = getOrigin(constraint, 'child_origin')
    # create parent joint
    parent_joint = createContinuousJoint(f'{constraint.get("name")}_parent_joint',
                                    constraint.find('parent').get('link'),
                                    parent_link.get('name'),
                                    p_xyz,
                                    p_rpy,
                                    getAxis(constraint, 'parent_axis'))
    # create child joint
    child_joint = createFixedJoint(f'{constraint.get("name")}_child_joint',
                                    constraint.find('child').get('link'),
                                    child_link.get('name'),
                                    c_xyz,
                                    c_rpy)
    # create detachable joint
    detachable_joint = createDetachableJoint(constraint, model_name)
    # create preserve fixed joints
    preserve_joints = createPreserveFixedJoints((child_joint.get('name'),))
    return parent_joint, parent_link, child_joint, child_link, detachable_joint, *preserve_joints


def createPrismaticConstraint(constraint:etree.Element, model_name:str)->tuple:
    """
    Create a prismatic constraint with the given constraint and model_name
    Args:
        constraint: The constraint element
        model_name: The name of the model
    Returns:
        A tuple of dummy links and joints
    """
    # create parent and child links
    parent_link = createLink(f'{constraint.get("name")}_parent')
    child_link = createLink(f'{constraint.get("name")}_child')

    p_xyz, p_rpy = getOrigin(constraint, 'parent_origin')
    c_xyz, c_rpy = getOrigin(constraint, 'child_origin')
    # create parent and child joints
    parent_joint = createPrismaticJoint(f'{constraint.get("name")}_parent_joint',
                                    constraint.find('parent').get('link'),
                                    parent_link.get('name'),
                                    p_xyz,
                                    p_rpy,
                                    getAxis(constraint, 'parent_axis'))
    child_joint = createFixedJoint(f'{constraint.get("name")}_child_joint',
                                    constraint.find('child').get('link'),
                                    child_link.get('name'),
                                    c_xyz,
                                    c_rpy)
    # create detachable joint
    detachable_joint = createDetachableJoint(constraint, model_name)
    # create preserve fixed joints
    preserve_joints = createPreserveFixedJoints((child_joint.get('name'),))
    return parent_joint, parent_link, child_joint, child_link, detachable_joint, *preserve_joints


def createUniversalConstraint(constraint:etree.Element, model_name:str)->tuple:
    """
    Create a universal constraint with the given constraint and model_name
    Args:
        constraint: The constraint element
        model_name: The name of the model
    Returns:
        A tuple of dummy links and joints
    """
    # create parent and child links
    parent_link: etree.Element = createLink(f'{constraint.get("name")}_parent')
    child_link = createLink(f'{constraint.get("name")}_child')

    p_xyz, p_rpy = getOrigin(constraint, 'parent_origin')
    c_xyz, c_rpy = getOrigin(constraint, 'child_origin')
    # create parent and child joints
    parent_joint = createContinuousJoint(f'{constraint.get("name")}_parent_joint',
                                    constraint.find('parent').get('link'),
                                    parent_link.get('name'),
                                    p_xyz,
                                    p_rpy,
                                    getAxis(constraint, 'parent_axis'))
    child_joint = createContinuousJoint(f'{constraint.get("name")}_child_joint',
                                        constraint.find('child').get('link'),
                                        child_link.get('name'),
                                        c_xyz,
                                        c_rpy,
                                        getAxis(constraint, 'child_axis'))
    # create detachable joint
    detachable_joint = createDetachableJoint(constraint, model_name)
    # return parent joint, parent link, child joint, child link and detachable joint
    return parent_joint, parent_link, child_joint, child_link, detachable_joint


def createDetachableJointElements(constraint:etree.Element, model_name:str)->tuple:
    """
    Create detachable joint elements with the given constraint and model_name
    Args:
        constraint: The constraint element
        model_name: The name of the model
    Returns:
        A tuple of dummy links and joints
    """
    # choose the type of constraint and create elements
    constraint_type = constraint.get('type')
    match constraint_type:
        case 'fixed' | 'link':
            return createFixedConstraint(constraint, model_name)
        case 'spherical' | 'spherical_joint':
            return createSphericalConstraint(constraint, model_name)
        case 'universal' | 'universal_joint':
            return createUniversalConstraint(constraint, model_name)
        case 'revolute' | 'revolute_joint':
            return createRevoluteConstraint(constraint, model_name)
        case 'prismatic' | 'prismatic_joint':
            return createPrismaticConstraint(constraint, model_name)
        case _:
            logging.warning(
                "Unsupported constraint type '%s' for constraint '%s'; no detachable joint elements created.",
                constraint_type,
                constraint.get('name'),
            )
    return tuple()
    
def addDetachableJoints(tree:etree.ElementTree)->etree.ElementTree:
    """
    Add detachable joints to the urdf tree
    Args:
        tree: The urdf tree
    Returns:
        The urdf tree with detachable joints added
    """
    root = tree.getroot()
    constraints = root.findall('constraint')
    added_any = False
    # Add detachable joints for each constraint
    for constraint in constraints:
        elements = createDetachableJointElements(constraint, root.get('name'))
        if not elements:
            logging.warning(
                "No detachable joint elements were generated for constraint '%s'.",
                constraint.get('name'),
            )
            continue
        for element in elements:
            root.append(element)
        added_any = True
    if not added_any:
        logging.warning(
            "No detachable joint elements were added to the Gazebo URDF tree for robot '%s'.",
            root.get('name'),
        )
    return tree
    