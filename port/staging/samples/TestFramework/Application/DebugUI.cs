// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public struct DebugUI
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DebugUI(UIManager inUIManager, Font inFont)
	{
		mUI = inUIManager;
		mFont = inFont;

		// Load UI texture with commonly used UI elements
		using var texture_stream = new AssetStream("UI.tga");
		Surface texture_surface = LoadTGA(texture_stream.Get());
		if (texture_surface == null)
			FatalError("Failed to load UI.tga");
		mUITexture = mUI.GetRenderer().CreateTexture(texture_surface);

		// Install callback that pops a layer when the deactivate animation finishes
		mUI.SetDeactivatedAction(() => {
			mUI.PopLayer();
		});

		// Don't want to draw any layers that are not active
		mUI.SetDrawInactiveLayers(false);
	}

	/// <summary>
	/// Create a new (sub) menu
	/// </summary>
	public UIElement CreateMenu()
	{
		mUI.PushLayer();

		UIImage background = new UIImage();
		background.SetRelativeX(10);
		background.SetRelativeY(10);
		background.SetImage(new UITexturedQuad(mUITexture, 0, 0, 33, 30, 4, 4, 24, 21));
		mUI.Add(background);

		UIVerticalStack stack = new UIVerticalStack();
		stack.SetRelativeX(10);
		stack.SetRelativeY(10);
		stack.SetPaddingRight(10);
		stack.SetPaddingBottom(10);
		background.Add(stack);

		return stack;
	}

	/// <summary>
	/// Add items to the menu
	/// </summary>
	public UIStaticText CreateStaticText(UIElement inMenu, string inText)
	{
		UIStaticText text = new UIStaticText();
		text.SetText(inText);
		text.SetFont(mFont);
		inMenu.Add(text);
		return text;
	}

	// PORT-TODO(type): UITextButton::ClickAction is std::function<void()>, which has no type map entry; Action is provisional
	public UITextButton CreateTextButton(UIElement inMenu, string inName, Action inAction)
	{
		UITextButton button = new UITextButton();
		button.SetText(inName);
		button.SetFont(mFont);
		button.SetClickAction(inAction);
		button.SetTextPadding(0, 24, 0, 0);
		button.SetPaddingRight(24);
		inMenu.Add(button);
		return button;
	}

	// PORT-TODO(type): UICheckBox::ClickAction is std::function<void(EState)>, which has no type map entry; Action is provisional
	public UICheckBox CreateCheckBox(UIElement inMenu, string inName, bool inInitiallyChecked, Action<UICheckBox.EState> inAction)
	{
		UICheckBox check_box = new UICheckBox();
		check_box.SetUncheckedStateQuad(new UITexturedQuad(mUITexture, 48, 0, 16, 16));
		check_box.SetCheckedStateQuad(new UITexturedQuad(mUITexture, 65, 0, 16, 16));
		check_box.SetFont(mFont);
		check_box.SetText(inName);
		check_box.SetClickAction(inAction);
		check_box.SetState(inInitiallyChecked ? UICheckBox.STATE_CHECKED : UICheckBox.STATE_UNCHECKED);
		check_box.SetPaddingRight(24);
		inMenu.Add(check_box);
		return check_box;
	}

	// PORT-TODO(type): UISlider::ValueChangedAction is std::function<void(float)>, which has no type map entry; Action is provisional
	public UISlider CreateSlider(UIElement inMenu, string inName, float inInitialValue, float inMinValue, float inMaxValue, float inStepValue, Action<float> inAction)
	{
		UIHorizontalStack horiz = new UIHorizontalStack();
		horiz.SetPaddingRight(24);
		inMenu.Add(horiz);

		UIStaticText text = new UIStaticText();
		text.SetFont(mFont);
		text.SetTextPadding(0, 24, 0, 0);
		text.SetText(inName);
		text.SetPaddingRight(20);
		horiz.Add(text);

		UISlider slider = new UISlider();
		slider.SetHeight(24);
		slider.SetWidth(250);
		slider.SetPaddingRight(20);
		slider.SetValue(inInitialValue);
		slider.SetRange(inMinValue, inMaxValue, inStepValue);
		slider.SetValueChangedAction(inAction);
		slider.SetSlider(new UITexturedQuad(mUITexture, 44, 37, 1, 9));
		slider.SetThumb(new UITexturedQuad(mUITexture, 31, 32, 11, 19));
		horiz.Add(slider);

		UIButton decr_button = new UIButton();
		decr_button.SetRepeat(0.5f, 0.2f);
		decr_button.SetButtonQuad(new UITexturedQuad(mUITexture, 0, 31, 17, 21));
		slider.Add(decr_button);
		slider.SetDecreaseButton(decr_button);

		UIButton incr_button = new UIButton();
		incr_button.SetRepeat(0.5f, 0.2f);
		incr_button.SetButtonQuad(new UITexturedQuad(mUITexture, 13, 31, 17, 21));
		slider.Add(incr_button);
		slider.SetIncreaseButton(incr_button);

		UIImage image = new UIImage();
		image.SetImage(new UITexturedQuad(mUITexture, 34, 0, 13, 24, 36, 2, 9, 20));
		horiz.Add(image);

		UIStaticText value = new UIStaticText();
		value.SetWidth(75);
		value.SetTextPadding(0, 5, 0, 5);
		value.SetWrap(true);
		value.SetTextAlignment(UIElement.RIGHT);
		value.SetFont(mFont);
		image.Add(value);
		slider.SetStaticText(value);

		return slider;
	}

	// PORT-TODO(type): UIComboBox::ItemChangedAction is std::function<void(int)>, which has no type map entry; Action is provisional
	public UIComboBox CreateComboBox(UIElement inMenu, string inName, List<string> inItems, int inInitialItem, Action<int> inAction)
	{
		UIHorizontalStack horiz = new UIHorizontalStack();
		horiz.SetPaddingRight(24);
		inMenu.Add(horiz);

		UIStaticText text = new UIStaticText();
		text.SetFont(mFont);
		text.SetTextPadding(0, 24, 0, 0);
		text.SetText(inName);
		text.SetPaddingRight(20);
		horiz.Add(text);

		UIComboBox combo = new UIComboBox();
		combo.SetHeight(24);
		combo.SetWidth(250);
		combo.SetPaddingRight(20);
		combo.SetItems(inItems);
		combo.SetCurrentItem(inInitialItem);
		combo.SetItemChangedAction(inAction);
		horiz.Add(combo);

		UIButton prev_button = new UIButton();
		prev_button.SetRepeat(0.5f, 0.2f);
		prev_button.SetButtonQuad(new UITexturedQuad(mUITexture, 0, 31, 17, 21));
		combo.Add(prev_button);
		combo.SetPreviousButton(prev_button);

		UIButton next_button = new UIButton();
		next_button.SetRepeat(0.5f, 0.2f);
		next_button.SetButtonQuad(new UITexturedQuad(mUITexture, 13, 31, 17, 21));
		combo.Add(next_button);
		combo.SetNextButton(next_button);

		UIStaticText value = new UIStaticText();
		value.SetTextPadding(0, 5, 0, 5);
		value.SetWrap(false);
		value.SetTextAlignment(UIElement.CENTER);
		value.SetFont(mFont);
		combo.Add(value);
		combo.SetStaticText(value);

		return combo;
	}

	/// <summary>
	/// Show it
	/// </summary>
	public void ShowMenu(UIElement inMenu)
	{
		UIHorizontalStack.sUniformChildWidth(inMenu);
		mUI.AutoLayout();
		mUI.SwitchToState(UIManager.STATE_ACTIVATING);
	}

	/// <summary>
	/// Go back to the main menu
	/// </summary>
	public void BackToMain()
	{
		while (mUI.GetNumLayers() > 2)
			mUI.PopLayer();
	}

	/// <summary>
	/// Show or hide the entire menu
	/// </summary>
	public void ToggleVisibility()
	{
		if (mUI.GetNumLayers() > 2)
			mUI.SwitchToState(UIManager.STATE_DEACTIVATING);
		else
			mUI.SetVisible(!mUI.IsVisible());
	}

	private UIManager mUI;
	private Font mFont;
	private Texture mUITexture;
}
