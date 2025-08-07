from reportlab.lib.pagesizes import letter
from reportlab.pdfgen import canvas
from reportlab.lib.units import inch
from reportlab.platypus import SimpleDocTemplate, Paragraph, Spacer, Image
from reportlab.lib.styles import getSampleStyleSheet

def create_report():
    doc = SimpleDocTemplate("acs_simulation_report.pdf", pagesize=letter)
    styles = getSampleStyleSheet()
    story = []

    # Title page
    story.append(Paragraph("Satellite Attitude Control Simulation", styles['Title']))
    story.append(Spacer(1, 0.5*inch))
    story.append(Paragraph("Author: [Your Name]", styles['Normal']))
    story.append(Spacer(1, 1*inch))

    # Background
    story.append(Paragraph("Background", styles['Heading1']))
    story.append(Paragraph(
        "This project simulates a satellite's attitude control system (ACS) using reaction wheels and magnetorquers. "
        "Attitude control is critical for orienting satellites for communication, imaging, or scientific missions. "
        "The simulation models dynamics, applies PID control, and compares performance metrics.",
        styles['Normal']))
    story.append(Spacer(1, 0.5*inch))

    # Simulation Description
    story.append(Paragraph("Simulation Description", styles['Heading1']))
    story.append(Paragraph(
        "The simulation uses a PID controller to compute torques for aligning a satellite to target orientations. "
        "Two control modes are tested: reaction wheels (direct torque) and magnetorquers (magnetic moment interacting with Earth's field). "
        "The satellite's dynamics include inertia and random disturbances. Visualizations include 3D animations and plots.",
        styles['Normal']))
    story.append(Spacer(1, 0.5*inch))

    # Key Results
    story.append(Paragraph("Key Results", styles['Heading1']))
    story.append(Paragraph(
        "Reaction wheels generally show faster settling times and lower overshoots compared to magnetorquers. "
        "Magnetorquers are limited by magnetic field interactions, leading to slower responses. "
        "See plots for detailed comparisons of attitude, angular velocity, and torque.",
        styles['Normal']))
    story.append(Spacer(1, 0.25*inch))
    story.append(Image('C:\\acs_simulator\\angular_velocity_comparison.png', width=4*inch, height=2*inch))
    story.append(Image('C:\\acs_simulator\\torque_comparison.png', width=4*inch, height=2*inch))
    story.append(Spacer(1, 0.5*inch))

    # Insights and Future Work
    story.append(Paragraph("Insights and Future Work", styles['Heading1']))
    story.append(Paragraph(
        "Insights: Reaction wheels are more effective for precise control, while magnetorquers are power-efficient but slower. "
        "Challenges include tuning PID gains and modeling realistic disturbances. "
        "Future work: Incorporate realistic magnetic field models, add sensor noise, and test adaptive control algorithms.",
        styles['Normal']))

    doc.build(story)

create_report()